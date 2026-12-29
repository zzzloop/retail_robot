import asyncio
import base64
import logging
from copy import deepcopy
from datetime import datetime, timezone
from time import monotonic, perf_counter
from uuid import uuid4

from server_client import PROTOCOL_VERSION
from vla.client import ARMS, validate_prompt
from vla.completion import CompletionDetector, pick_settings


logger = logging.getLogger(__name__)
TERMINAL = {"DONE", "CANCELLED", "FAILED"}
STATIONS = {"shelf_1": "货架 B1", "shelf_2": "货架 B2", "shelf_3": "货架 B3", "counter": "前台 A"}
CAMERAS = {"head", "left_wrist", "right_wrist"}


def utc_now():
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds")


class TaskCancelled(Exception):
    pass


class TaskPaused(Exception):
    pass


class PickConfirmed(Exception):
    pass


class TaskEngine:
    def __init__(self, config, navigation, hardware, vla, executor, live):
        self.config = config
        self.mode = config["navigation_mode"]
        self.simulation = config["hardware_mode"] == "mock"
        self.nav = navigation
        self.hardware = hardware
        self.vla = vla
        self.executor = executor
        self.live = live
        self.worker_id = uuid4().hex
        self.report = None
        self.assignment = None
        self.available = False
        self.peer_compatible = False
        self.locked = False
        self.detail = "正在检查控制器"
        self.pending_controls = []
        self.handled = set()
        self.confirmed = set()
        self.pause = self.cancel = False
        self.connection_lost = False
        self.previews = {}
        self.preview_sent_at = -float("inf")

    def packet(self):
        packet = {
            "worker_id": self.worker_id, "protocol_version": PROTOCOL_VERSION,
            "navigation_mode": self.mode, "simulation": self.simulation,
            "available": (self.peer_compatible and self.available
                          and self.report is None and self.assignment is None),
            "detail": self.detail, "task": deepcopy(self.report),
        }
        interval = self.config["camera_preview_seconds"]
        if interval and monotonic() - self.preview_sent_at >= interval:
            packet["previews"] = self.previews
            self.preview_sent_at = monotonic()
        return packet

    def receive(self, reply):
        self.peer_compatible = reply.get("protocol_version") == PROTOCOL_VERSION
        if not self.peer_compatible:
            self.connection_failed()
            return
        if self.report and reply.get("terminal_ack") == self.report["task_id"]:
            if self.report["phase"] in TERMINAL:
                self.report = None
        if not reply["accepted"] or not self.live():
            self.connection_failed()
            return
        if reply.get("assignment") and self.report is None and self.assignment is None:
            self.assignment = reply["assignment"]
        for command in reply.get("controls", []):
            if self.report and self.report["phase"] not in TERMINAL:
                self._control(command)
            elif self.assignment and command["task_id"] == self.assignment["task_id"]:
                self.pending_controls.append(command)

    def connection_failed(self):
        if self.assignment is not None or (self.report and self.report["phase"] not in TERMINAL):
            self.connection_lost = True

    def _control(self, command):
        key = command["command_id"]
        if command["task_id"] != self.report["task_id"] or key in self.handled:
            return
        self.handled.add(key)
        self.report["ack_controls"].append(key)
        self._bump()
        action = command["action"]
        if action == "pause":
            self.pause = True
        elif action == "cancel":
            self.cancel = True
        else:
            wait = self.report["wait"]
            if not wait or (action, command["gate_id"], command["station_id"]) != (
                    wait["command"], wait["gate_id"], wait["station_id"]):
                return
            if wait["gate_id"] in self.confirmed:
                return
            self.confirmed.add(wait["gate_id"])
        self.report["operator_actions"].append({"at": utc_now(), "action": action,
                                                "station_id": command["station_id"],
                                                "gate_id": command["gate_id"]})
        self._log("收到操作员指令：" + {
            "pause": "暂停", "cancel": "取消", "confirm_arrival": "到达确认",
            "confirm_pick": "抓取及撤离确认", "confirm_handover": "人工接收确认",
        }[action])

    def _bump(self):
        self.report["sequence"] += 1

    def _log(self, message):
        self.report["events"].append({"at": utc_now(), "message": message})
        self.report["events"] = self.report["events"][-60:]
        self._bump()
        logger.info("%s | %s", self.report["task_id"][:8], message)

    def _phase(self, phase, step, message, target=None):
        self.report.update(phase=phase, step=step, message=message, target=target, wait=None)
        self._log(message)

    def _gate(self, command, target, label):
        gate_id = uuid4().hex
        self.report["wait"] = {"command": command, "station_id": target, "gate_id": gate_id, "label": label}
        self._log(label)
        return gate_id

    def _guard(self, pick_gate=None):
        if self.cancel:
            raise TaskCancelled("操作员取消订单")
        if self.connection_lost or not self.live():
            raise RuntimeError("服务器通信中断，已停止接收新动作")
        if self.pause:
            raise TaskPaused()
        if pick_gate and pick_gate in self.confirmed:
            raise PickConfirmed()

    async def _guarded(self, operation, timeout, pick_gate=None):
        task = asyncio.ensure_future(operation)
        deadline = monotonic() + timeout
        try:
            while True:
                self._guard(pick_gate)
                remaining = deadline - monotonic()
                if remaining <= 0:
                    raise TimeoutError("等待操作超时")
                done, _ = await asyncio.wait({task}, timeout=min(0.02, remaining))
                if done:
                    self._guard(pick_gate)
                    return task.result()
        finally:
            if not task.done():
                task.cancel()
            await asyncio.gather(task, return_exceptions=True)

    async def _hardware(self, operation):
        return await asyncio.wait_for(operation, self.config["hardware_call_timeout_seconds"])

    async def _wait_for_gate(self, gate):
        while gate not in self.confirmed:
            await asyncio.sleep(0.02)

    async def _set_base(self, owner):
        if await self._hardware(self.hardware.set_base_motion(owner)) is not True:
            raise RuntimeError("底盘控制权或驻停联锁未确认")

    async def _hold(self, preserve_grip):
        if await self._hardware(self.hardware.hold(preserve_grip=preserve_grip)) is not True:
            raise RuntimeError("机械臂控制器未确认保持")

    async def _wait_base_stopped(self, target, step):
        self._phase("CONFIRM_BASE_STOPPED", step, f"正在确认{STATIONS[target]}驻停", target)
        await self._set_base(None)
        deadline = monotonic() + self.config["base_stop_timeout_seconds"]
        while monotonic() < deadline:
            self._guard()
            if (await self._hardware(self.hardware.feedback())).base_stopped is True:
                return
            await asyncio.sleep(0.05)
        raise RuntimeError("底盘驻停反馈超时")

    async def _navigate(self, target, returning=False):
        step = 3 if returning else 1
        self._phase("NAV_TO_COUNTER" if returning else "NAV_TO_SHELF", step,
                    "正在返回前台" if returning else f"正在前往{STATIONS[target]}", target)
        await self._hold(returning)
        self._guard()
        await self._set_base(self.mode)
        self._guard()
        movement = asyncio.create_task(self.nav.navigate_to(target))
        try:
            if self.nav.operator_required:
                await asyncio.sleep(0)
                self._phase("WAITING_OPERATOR", step, f"请人工遥控前往{STATIONS[target]}，驻停后确认", target)
                gate = self._gate("confirm_arrival", target, "确认到达 " + STATIONS[target])
                await self._guarded(self._wait_for_gate(gate), self.config["operator_timeout_seconds"])
                if not self.nav.confirm_arrival(target):
                    raise RuntimeError("人工导航目标已变更")
            await self._guarded(movement, self.config["operator_timeout_seconds"])
        finally:
            if not movement.done():
                movement.cancel()
            await asyncio.gather(movement, return_exceptions=True)
        await self._wait_base_stopped(target, step)

    def _mark_sent(self, prompt):
        self.report["prompt_sent"] = prompt
        self._bump()

    async def _pick_feedback(self, arm, *, images=False):
        feedback = await self._hardware(self.hardware.feedback(images=images, arm=arm))
        if feedback.base_stopped is not True:
            raise RuntimeError("抓取期间底盘驻停反馈无效")
        if feedback.gripper_arm != arm:
            raise RuntimeError("夹爪反馈侧与订单指定手臂不一致")
        return feedback

    async def _pick(self, order):
        target = order["station_id"]
        arm = order["arm"]
        prompt = validate_prompt(order["product_id"], arm, order["prompt"])
        settings = pick_settings(self.config["pick"], arm)
        completion = CompletionDetector(settings, self.executor.period)
        self._phase("VLA_PICK", 2, "正在抓取商品", target)
        self.report["pick_started_at"] = utc_now()
        self._bump()
        session = self.executor.begin()
        gate = None
        automatic_done = False
        deadline = monotonic() + settings["timeout_seconds"]
        try:
            while not automatic_done:
                self._guard(gate)
                remaining = deadline - monotonic()
                if remaining <= 0:
                    raise TimeoutError("抓取确认超时")
                observation_time = monotonic()
                feedback = await self._pick_feedback(arm, images=True)
                self._guard(gate)
                started = perf_counter()
                try:
                    actions = await self._guarded(
                        self.vla.infer(order["product_id"], arm, prompt, feedback, self._mark_sent),
                        min(remaining, self.config["vla"]["inference_timeout_seconds"]), gate,
                    )
                finally:
                    self.report["inference_ms"].append(round((perf_counter() - started) * 1000, 2))
                    self._bump()
                self.executor.load(session, actions, observation_time)
                while self.executor.pending:
                    await self.executor.wait_for_step()
                    self._guard(gate)
                    if monotonic() >= deadline:
                        raise TimeoutError("抓取确认超时")
                    feedback = await self._pick_feedback(arm)
                    self._guard(gate)
                    if completion.observe(feedback):
                        automatic_done = True
                        break
                    action = self.executor.pop(session)
                    await self._hardware(self.hardware.apply_action(action, arm=arm))
                    if (completion.mode == "manual" and gate is None
                            and (not self.simulation or feedback.simulated_pick)):
                        gate = self._gate("confirm_pick", target, "确认商品已抓牢、机械臂已撤离并处于安全运输姿态")
        except PickConfirmed:
            self.report["pick_verification"] = "manual"
        finally:
            self.executor.stop()
            self.report["pick_ended_at"] = utc_now()
            self._bump()
        # The gripper and arm hold precede any motion permit for the return trip.
        await self._hold(True)
        await self.vla.close()
        self._guard()
        if automatic_done:
            self.report["pick_verification"] = "simulation" if completion.mode == "mock" else "feedback"
        self._phase("VERIFY_PICK", 2, "动作块已清空，正在复核抓取、撤离及运输姿态", target)
        completion.reset()
        verify_deadline = monotonic() + self.config["base_stop_timeout_seconds"]
        while monotonic() < verify_deadline:
            self._guard()
            feedback = await self._pick_feedback(arm)
            if completion.observe(feedback, operator_confirmed=gate in self.confirmed):
                self._phase("ARM_TRANSPORT_HOLD", 2, "机械臂已保持运输姿态并保留夹持", target)
                return
            await asyncio.sleep(self.executor.period)
        raise RuntimeError("抓取、撤离或安全运输姿态复核失败")

    async def _handover(self, arm):
        self._phase("PRODUCT_HANDOVER", 4, "正在交付商品", "counter")
        if not self.simulation or self.mode == "manual":
            gate = self._gate("confirm_handover", "counter", "确认商品已被接稳或有安全支撑")
            await self._guarded(self._wait_for_gate(gate), self.config["operator_timeout_seconds"])
        self._guard()
        feedback = await self._hardware(self.hardware.feedback())
        self._guard()
        if feedback.base_stopped is not True or await self._hardware(self.hardware.release_to_operator(arm=arm)) is not True:
            raise RuntimeError("交付联锁未通过或夹爪释放未确认")
        self._phase("DONE", 5, "任务完成", "counter")

    async def _safe_stop(self):
        self.executor.stop()
        safe = True
        steps = (
            lambda: self._set_base(None),
            lambda: self._hold(True),
            lambda: self._hardware(self.nav.cancel()),
            lambda: self._hardware(self.vla.close()),
        )
        for operation in steps:
            try:
                await operation()
            except Exception as exc:
                logger.error("停止或保持未确认：%s", exc)
                safe = False
        try:
            safe = (await self._hardware(self.hardware.feedback())).base_stopped is True and safe
        except Exception:
            logger.exception("无法读取驻停反馈")
            safe = False
        return safe

    async def _abort(self, terminal, error):
        verified = await self._safe_stop()
        self.report["safe_recovered"] = verified
        self.report["error"] = error
        if self.simulation and verified:
            self.hardware.reset_after_fault()
        else:
            self.locked = True
        message = error if self.simulation else ("订单已取消" if terminal == "CANCELLED" else "订单执行中止，请联系操作员")
        self._log(error)
        self._phase(terminal, self.report["step"], message)

    async def _execute(self, order):
        arm = order.get("arm")
        self.report = {"task_id": order["task_id"], "arm": arm if arm in ARMS else None,
                       "sequence": 0, "step": 0, "wait": None,
                       "phase": "NAV_TO_SHELF", "message": "正在检查控制器",
                       "ack_controls": [], "operator_actions": [], "events": [], "inference_ms": []}
        self.pause = self.cancel = False
        self.handled.clear()
        self.confirmed.clear()
        for command in self.pending_controls:
            self._control(command)
        self.pending_controls.clear()
        try:
            self._guard()
            if order["simulation"] != self.simulation or order["navigation_mode"] != self.mode:
                raise ValueError("下单后的工控机模式发生变化")
            if order["station_id"] not in STATIONS or order["station_id"] == "counter":
                raise ValueError("订单货架无效")
            validate_prompt(order["product_id"], arm, order["prompt"])
            if not await self._hardware(self.hardware.ready()):
                raise RuntimeError("硬件当前不接受新任务")
            await self._navigate(order["station_id"])
            await self._pick(order)
            await self._navigate("counter", returning=True)
            await self._handover(arm)
        except TaskPaused:
            verified = await self._safe_stop()
            self.report["safe_recovered"] = verified
            if not verified:
                await self._abort("FAILED", "暂停后的保持或驻停未确认")
                return
            self._phase("PAUSED", self.report["step"], "已暂停并保持，等待操作员取消")
            while self.live() and not self.connection_lost and not self.cancel:
                await asyncio.sleep(0.05)
            await self._abort("CANCELLED" if self.cancel else "FAILED",
                              "操作员取消订单" if self.cancel else "暂停期间通信中断")
        except TaskCancelled as exc:
            await self._abort("CANCELLED", str(exc))
        except asyncio.CancelledError:
            await self._safe_stop()
            raise
        except Exception as exc:
            await self._abort("FAILED", str(exc) or "操作超时")

    async def run(self):
        while True:
            if self.assignment is not None and self.report is None:
                order, self.assignment = self.assignment, None
                self.available = False
                self.detail = "执行订单"
                await self._execute(order)
                self.connection_lost = False
            elif self.report is None:
                try:
                    self.available = not self.locked and bool(await self._hardware(self.hardware.ready()))
                    self.detail = "可接单" if self.available else "等待控制器就绪或现场复位"
                except Exception:
                    self.available = False
                    self.detail = "控制器状态读取失败"
                await asyncio.sleep(0.25)
            else:
                await asyncio.sleep(0.05)

    async def preview_loop(self):
        interval = self.config["camera_preview_seconds"]
        if not interval:
            return
        while True:
            try:
                frames = await self._hardware(self.hardware.camera_previews())
                self.previews = {
                    name: base64.b64encode(frame).decode("ascii")
                    for name, frame in frames.items()
                    if name in CAMERAS and isinstance(frame, bytes) and len(frame) <= 200_000
                }
            except Exception:
                self.previews = {}
            await asyncio.sleep(interval)
