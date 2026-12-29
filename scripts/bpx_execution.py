"""Run confirmed retail arm stages through the existing BPX ROS1 bridge."""

import argparse
import os
import sys
import threading
import time
from collections import deque
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
BUNDLED_BPX = ROOT / "bpx"
sys.path.insert(0, str(ROOT))

from bpx_monitor import monitor
from bpx_orders import InferenceOrders, TERMINAL, timestamp
from check_bpx import ARM_MOTORS, require_ros_master
from vla.client import PLACE_PROMPT


ARM_LABELS = {"left": "左臂", "right": "右臂"}
ARM_COMMAND_NAMES = {
    "left": ("damiao_motor1", "damiao_motor2", "damiao_motor3", "damiao_motor4",
             "feetech_motor3", "feetech_motor4", "feetech_motor5", "feetech_motor9"),
    "right": ("damiao_motor5", "damiao_motor6", "damiao_motor7", "damiao_motor8",
              "feetech_motor6", "feetech_motor7", "feetech_motor8", "feetech_motor10"),
}
FIRST_GRIPPER = 19
MAX_ACTION_AGE = 1.2
STALE_CHUNK_REASON = "丢弃已过期的 π0.5 动作块，等待重新推理"
WATCHDOG_AGE = 1.0
FEETECH_VALID_TOPIC = "/feetech_feedback_valid_mask"
FEETECH_COMPLETE_MASK = (1 << 10) - 1
RETAIL_COMMAND_TOPIC = "/retail_bpx/arm_commands"
GRASP_STABLE_SECONDS = 1.5
GRASP_SETTLE_TOLERANCE = 0.035
GRASP_MIN_CLOSE = 0.10
GRASP_MIN_ARM_TRAVEL = 0.08
GRASP_MIN_SAMPLES = 8


def make_bridge(stock):
    """Keep BPX's feedback, pose planner, OpenPI client and command publisher."""
    from std_msgs.msg import UInt16

    np = stock.np
    mapping = stock.bpx_mapping

    class RetailBridge(stock.BpxPolicyBridge):
        def __init__(self, config, waist_secured=False):
            self.waist_secured = waist_secured
            self.owner_pid = int(os.getenv("RETAIL_BPX_OWNER_PID", "0"))
            self.graph_at = 0.0
            self.arm_only_receivers = False
            self.eyou_publisher = False
            self.feetech_mask = None
            self.feetech_samples_at = [-float("inf")] * 10
            self.trial = None
            self.outcome = {}
            super().__init__(config)
            self.subscribers.append(stock.rospy.Subscriber(
                FEETECH_VALID_TOPIC, UInt16, self._on_feetech_mask, queue_size=1,
            ))
            threading.Thread(target=self._watch_lease, name="retail-lease", daemon=True).start()

        def _on_feetech_mask(self, message):
            now = time.monotonic()
            with self.lock:
                self.feetech_mask = message.data & FEETECH_COMPLETE_MASK
                for index in range(10):
                    if self.feetech_mask & (1 << index):
                        self.feetech_samples_at[index] = now

        def _feetech_reason(self, now):
            if self.feetech_mask is None:
                return "等待 Feetech 有效反馈 /feetech_feedback_valid_mask"
            # The driver retains the last accepted position when a servo is absent from a batch.
            stale = [str(index) for index, sample_at in enumerate(self.feetech_samples_at, 1)
                     if now - sample_at > self.sensor_timeout_sec]
            if stale:
                return f"Feetech 舵机有效反馈超时：ID {', '.join(stale)}"
            return ""

        def _sensor_report_locked(self, now=None):
            now = time.monotonic() if now is None else now
            report = super()._sensor_report_locked(now)
            reason = self._feetech_reason(now)
            if reason:
                report["ready"] = False
                report["stale"].append("feetech_valid_mask")
            report["feetech_mask"] = self.feetech_mask
            report["waist_command_isolated"] = self.arm_only_receivers
            return report

        def read_previews(self):
            with self.lock:
                now = time.monotonic()
                return {key: value for key, value in self.images.items()
                        if now - self.image_times[key] <= self.sensor_timeout_sec}

        def status_locked(self):
            report = super().status_locked()
            report.update(can_enable=False, can_start_pose=False, retail_wait_reason=self.readiness())
            return report

        def set_start_pose(self):
            return {"ok": False, "error": "本次回位由零售管理员确认后的订单触发"}

        def set_prompt(self, prompt):
            return {"ok": False, "error": "指令来自当前零售订单"}

        def set_enabled(self, requested):
            if requested:
                return {"ok": False, "error": "本次策略使能由零售管理员确认后的订单触发"}
            self.stop("现场停用")
            return {"ok": True, "status": self.status()}

        def _publisher_watchdog_loop(self):
            while not self.shutdown_event.is_set() and not stock.rospy.is_shutdown():
                arm_only_receivers = False
                eyou_publisher = False
                try:
                    own = stock.rospy.get_name()
                    published, subscribed, _ = stock.rosgraph.Master(own).getSystemState()
                    publishers = dict(published)
                    topic = stock.rospy.resolve_name(self.topics["command"])
                    conflicts = sorted(set(publishers.get(topic, [])) - {own})
                    error = "/cmd_vel 存在发布者，请隔离底盘控制" if publishers.get("/cmd_vel") else ""
                    consumers = set(dict(subscribed).get(topic, []))
                    eyou_topic = stock.rospy.resolve_name(self.topics["feedback_eyou"])
                    eyou_publisher = bool(publishers.get(eyou_topic))
                    if self.waist_secured and not error and (
                            eyou_publisher or any(node.endswith("/eyou_motor_node") for node in consumers)):
                        error = "腰部机械固定模式检测到 Eyou 驱动，需现场确认腰部隔离"
                    driver_groups = [set(publishers.get(stock.rospy.resolve_name(self.topics[key]), []))
                                     for key in ("feedback_damiao", "feedback_feetech")]
                    for key, nodes in zip(("Damiao", "Feetech"), driver_groups):
                        if not error and (len(nodes) != 1 or not nodes <= consumers):
                            error = f"{key} 的驱动未同时发布反馈并订阅电机命令"
                    expected = driver_groups[0] | driver_groups[1]
                    arm_only_receivers = len(expected) == 2 and consumers == expected
                    if not error and topic == RETAIL_COMMAND_TOPIC and not arm_only_receivers:
                        error = "零售动作专用话题必须只连接达妙与飞特驱动"
                    mask_nodes = set(publishers.get(FEETECH_VALID_TOPIC, []))
                    if not error and mask_nodes and mask_nodes != driver_groups[1]:
                        error = "Feetech 有效反馈掩码与关节反馈来自不同的 ROS 节点"
                    checked_at = time.monotonic()
                except Exception as exc:
                    conflicts, error, checked_at = [], str(exc), 0.0
                with self.lock:
                    self.command_conflicts = conflicts
                    self.publisher_check_error = error
                    self.graph_at = checked_at
                    self.arm_only_receivers = arm_only_receivers
                    self.eyou_publisher = eyou_publisher
                self.shutdown_event.wait(0.25)

        def _query_command_conflicts(self):
            with self.lock:
                if self.publisher_check_error or time.monotonic() - self.graph_at >= WATCHDOG_AGE:
                    raise RuntimeError(self.publisher_check_error or "ROS 控制权检查已过期")
                return self.command_conflicts.copy()

        def _guard_reason(self, now):
            if self.owner_pid and os.getppid() != self.owner_pid:
                return "零售硬件启动进程已退出"
            if self.publisher_check_error:
                return self.publisher_check_error
            if self.command_conflicts or now - self.graph_at >= WATCHDOG_AGE:
                return "ROS 电机命令独占检查未通过或底盘发布者存在"
            connections = self.command_publisher.get_num_connections()
            if connections < 2:
                return "Damiao / Feetech 电机订阅未就绪"
            if self.topics["command"] == RETAIL_COMMAND_TOPIC and connections != 2:
                return "零售动作专用话题出现额外连接"
            if not self.network_connected or not self.client.connected:
                return "OpenPI 连接中断"
            metadata = self.client.metadata
            if (metadata.get("action_horizon"), metadata.get("raw_action_dim")) != (self.action_horizon, mapping.MODEL_DIM):
                return "当前模型未声明兼容的一代 BPX 30×23 动作接口"
            if self.trial is not None and self.trial["policy_metadata"] is not metadata:
                return "实机订单的 OpenPI 连接发生变化"
            eyou_time = self.feedback_times.get("eyou")
            waist_reason = ""
            if eyou_time is not None and now - eyou_time > self.sensor_timeout_sec:
                waist_reason = "Eyou 腰部反馈已过期"
            elif eyou_time is None and (self.require_eyou_feedback or self.eyou_publisher
                                       or not self.arm_only_receivers or connections != 2):
                waist_reason = "腰部控制链路未隔离或配置要求实测反馈，等待 Eyou"
            elif (self.trial is not None and eyou_time is not None
                    and np.any(np.abs(self.feedback["eyou"] - self.trial["waist"]) > stock.START_POSE_TRACKING_WINDOW_RAD)):
                waist_reason = "Eyou 腰部偏离保持姿态"
            feetech_reason = self._feetech_reason(now)
            if waist_reason or feetech_reason:
                return "，".join(filter(None, (waist_reason, feetech_reason)))
            if self.trial is not None and self.trial["carrying"]:
                if any(now - self.feedback_times.get(key, -float("inf")) > self.sensor_timeout_sec
                       for key in ("damiao", "feetech")):
                    return "持物期间关节反馈超时"
                return ""
            report = self._sensor_report_locked(now)
            if not report["ready"]:
                keys = report["missing"] + report["stale"]
                return "缺失或超时：" + ", ".join(keys) if keys else "三路画面或关节反馈不同步"
            return ""

        def readiness(self):
            with self.lock:
                if self.trial is not None:
                    return "BPX 实机订单正在执行"
                if not self.publish_commands:
                    return "原 BPX 配置处于 DRY-RUN"
                return self._guard_reason(time.monotonic())

        def _measured(self):
            return mapping.hardware_feedback_vector(
                self._waist_hold_locked(), self.feedback["damiao"], self.feedback["feetech"]
            )

        def begin(self, order, permit):
            with self.lock:
                reason = self.readiness()
                if reason or permit <= time.monotonic():
                    raise RuntimeError(reason or "实机执行授权已过期")
                motors = ARM_MOTORS[order["arm"]]
                policy_metadata = self.client.metadata
                measured = self._measured()
                outside = np.flatnonzero((measured < mapping.HARDWARE_LOWER) | (measured > mapping.HARDWARE_UPPER))
                if outside.size:
                    index = outside[0]
                    raise RuntimeError(f"{mapping.COMMAND_NAMES[index]} 实测 {measured[index]:.4f} rad，超出 BPX 限位")
                result = super().set_start_pose()
                if not result["ok"]:
                    raise RuntimeError(result.get("error") or "BPX 拒绝回位")
                self.trial = {"id": order["task_id"], "prompt": order["prompt"], "permit": permit,
                              "motors": motors, "policy_metadata": policy_metadata,
                              "waist": measured[:3].copy(), "last": None, "sent": 0, "active": False,
                              "carrying": False, "placing": False, "place_sent": 0,
                              "detect_grasp": bool(order.get("place_prompt")), "grasp_samples": deque(),
                              "last_grasp_sample": None, "grasp_ready": False,
                              "hold_since": None, "hold_target": None,
                              "waist_measured": "eyou" in self.feedback_times,
                              "inference_baseline": self.inference_count}
                self.outcome = {}
                self._enforce(time.monotonic())
                return self._snapshot()

        def update(self, task_id, permit):
            with self.lock:
                now = time.monotonic()
                self._enforce(now)
                if self.trial is None:
                    return self._snapshot()
                if task_id != self.trial["id"] or now >= permit:
                    self._finish_locked("实机执行授权已过期或订单编号不一致")
                    return self._snapshot()
                self.trial["permit"] = permit
                if not self.trial["active"] and self.start_pose_phase == "reached":
                    previous = self.trial["last"]
                    measured = self._measured()
                    if np.any(np.abs(measured[3:] - self.start_pose_target[3:]) > self.start_pose_tolerance):
                        self._finish_locked("双臂反馈已偏离起始姿态")
                    elif previous is None:
                        self._finish_locked("回位没有已发布的关节目标")
                    else:
                        self.prompt = self.trial["prompt"]
                        result = super().set_enabled(True)
                        if not result["ok"]:
                            self._finish_locked(result.get("error") or "BPX 拒绝启用策略")
                        else:
                            self.trial["active"] = True
                            self.trial["hold_since"] = now
                            self.trial["grasp_origin"] = measured[self.trial["motors"]]
                            self.trial["widest_grip"] = float(self.trial["grasp_origin"][-1])
                return self._snapshot()

        def hold_grasp(self):
            with self.lock:
                now = time.monotonic()
                self._enforce(now)
                trial = self.trial
                if trial is not None and trial["sent"] and not trial["carrying"] and not trial["placing"]:
                    trial["hold_target"] = self._hold_target(trial, now)
                    trial["last"] = trial["hold_target"]
                    trial["carrying"] = True
                    trial["hold_since"] = None
                    super()._disable_locked("retail grasp hold", fault=False)
                    self._publish_carry_hold()
                return self._snapshot()

        def begin_place(self, prompt):
            with self.lock:
                now = time.monotonic()
                self._enforce(now)
                trial = self.trial
                if trial is not None and trial["carrying"] and self.inference_started_at is None:
                    if not self._sensor_report_locked(now)["ready"]:
                        return self._snapshot()
                    self.prompt = prompt
                    result = super().set_enabled(True)
                    if not result["ok"]:
                        self._finish_locked(result.get("error") or "BPX 拒绝启动放置策略")
                    else:
                        trial.update(carrying=False, placing=True, hold_since=now,
                                     place_inference_baseline=self.inference_count)
                return self._snapshot()

        def _publish_carry_hold(self):
            try:
                super()._publish_command(self.trial["hold_target"])
            except Exception as exc:
                self._finish_locked(f"BPX 持物保持发布失败：{exc}")

        def _observe_grasp(self, trial, measured, target, now):
            if not trial["detect_grasp"] or trial["placing"]:
                return
            motors = trial["motors"]
            sample = (self.feedback_times["damiao"], self.feedback_times["feetech"],
                      self.feetech_samples_at[motors[-1] - 11])
            if trial["last_grasp_sample"] is not None and any(
                    t <= previous for t, previous in zip(sample, trial["last_grasp_sample"])):
                return
            trial["last_grasp_sample"] = sample
            joints = measured[motors]
            wanted = target[motors]
            trial["widest_grip"] = max(trial["widest_grip"], float(joints[-1]))
            closed = trial["widest_grip"] - max(joints[-1], wanted[-1]) >= GRASP_MIN_CLOSE
            moved = np.max(np.abs(joints[:-1] - trial["grasp_origin"][:-1])) >= GRASP_MIN_ARM_TRAVEL
            tracking = np.max(np.abs(wanted[:-1] - joints[:-1])) <= 2 * GRASP_SETTLE_TOLERANCE
            samples = trial["grasp_samples"]
            if not (closed and moved and tracking):
                samples.clear()
                return
            samples.append((now, np.concatenate((joints, wanted))))
            while len(samples) > 1 and now - samples[1][0] >= GRASP_STABLE_SECONDS:
                samples.popleft()
            if (len(samples) >= GRASP_MIN_SAMPLES and now - samples[0][0] >= GRASP_STABLE_SECONDS
                    and np.ptp(np.stack([sample[1] for sample in samples]), axis=0).max() <= GRASP_SETTLE_TOLERANCE):
                trial["grasp_ready"] = True

        def _snapshot(self):
            if self.trial is None:
                return self.outcome.copy()
            trial = self.trial
            stage = "carry" if trial["carrying"] else "place" if trial["placing"] else "pick" if trial["active"] else "pose"
            return {"stage": stage, "sent": trial["sent"], "grasp_ready": trial["grasp_ready"],
                    "place_sent": trial["place_sent"], "place_inferences": self._place_inferences(trial),
                    "inferences": self.inference_count - trial["inference_baseline"],
                    "inference_ms": self.last_inference_ms, "holding": trial["hold_since"] is not None}

        def _place_inferences(self, trial):
            return self.inference_count - trial["place_inference_baseline"] if trial["placing"] else 0

        def stop(self, reason, success=False, *, fault=False):
            with self.lock:
                self._enforce(time.monotonic())
                if self.trial is not None:
                    sent = self.trial["place_sent"] if self.trial["placing"] else self.trial["sent"]
                    self._finish_locked(reason, success and sent > 0, fault=fault)
                return self._snapshot()

        def _enforce(self, now):
            trial = self.trial
            if trial is None:
                return
            reason = self._guard_reason(now)
            if now >= trial["permit"]:
                reason = "零售订单通信授权过期"
            elif (trial["hold_since"] is not None
                  and now - trial["hold_since"] >= float(self.config["inference_timeout_sec"])):
                reason = "保持期间等待新 π0.5 动作块超时"
            if reason:
                self._finish_locked(reason)

        def _watch_lease(self):
            while not self.shutdown_event.wait(0.02):
                with self.lock:
                    self._enforce(time.monotonic())
                    if self.trial is not None and self.trial["carrying"]:
                        self._publish_carry_hold()

        def _suspend_policy_locked(self, reason):
            if self.trial is not None:
                self._finish_locked(self._guard_reason(time.monotonic()) or reason)

        def _disable_locked(self, reason, fault):
            if self.trial is not None:
                self._finish_locked(self._guard_reason(time.monotonic()) or reason)
                return False
            return super()._disable_locked(reason, fault)

        def _finish_locked(self, reason, success=False, *, fault=True):
            trial, self.trial = self.trial, None
            super()._disable_locked(reason, fault=fault and not success)
            self.outcome = {"stage": "stopped", "reason": reason, "success": False, "sent": trial["sent"],
                            "inferences": self.inference_count - trial["inference_baseline"], "hold_sent": False,
                            "place_sent": trial["place_sent"], "place_inferences": self._place_inferences(trial),
                            "inference_ms": self.last_inference_ms}
            last = trial["last"]
            now = time.monotonic()
            connections = self.command_publisher.get_num_connections()
            if (last is None or self.publisher_check_error or self.command_conflicts
                    or now - self.graph_at >= WATCHDOG_AGE or connections < 2):
                return
            if ((self.topics["command"] == RETAIL_COMMAND_TOPIC or not trial["waist_measured"])
                    and (connections != 2 or not self.arm_only_receivers)):
                return
            try:
                super()._publish_command(self._hold_target(trial, now))
            except Exception as exc:
                self.outcome["reason"] += f"；保持命令发布失败：{exc}"
            else:
                self.outcome.update(hold_sent=True, success=success)

        def _hold_target(self, trial, now):
            if trial["hold_target"] is not None:
                return trial["hold_target"]
            hold = trial["last"].copy()
            if (not self._feetech_reason(now) and
                    all(now - self.feedback_times.get(key, float("-inf")) <= self.sensor_timeout_sec
                        for key in ("damiao", "feetech"))):
                measured = self._measured()
                indices = trial["motors"][:-1] if trial["active"] else list(range(3, FIRST_GRIPPER))
                hold[indices] = np.clip(measured[indices], mapping.HARDWARE_LOWER[indices], mapping.HARDWARE_UPPER[indices])
            return hold

        def _publish_command(self, command):
            now = time.monotonic()
            self._enforce(now)
            trial = self.trial
            if trial is None:
                return
            if self.start_pose_active:
                target = command.copy()
                target[:3] = trial["waist"]
            else:
                if not self.enabled or not trial["active"]:
                    return
                if not self.transient_hold_reason and self.active_chunk is not None:
                    if (self.last_chunk_time is None or now - self.last_chunk_time > MAX_ACTION_AGE
                            or self.last_observation_to_action_ms is None
                            or self.last_observation_to_action_ms > MAX_ACTION_AGE * 1000):
                        super()._suspend_policy_locked(STALE_CHUNK_REASON)
                if self.transient_hold_reason or self.active_chunk is None:
                    trial["grasp_samples"].clear()
                    if trial["hold_since"] is None:
                        trial["hold_since"] = now
                    trial["hold_target"] = self._hold_target(trial, now)
                    super()._publish_command(trial["hold_target"])
                    trial["last"] = trial["hold_target"]
                    return
                previous = trial["last"]
                target = previous.copy()
                motors = trial["motors"]
                arm_axes = motors[:-1]
                gripper = motors[-1]
                step = self.start_pose_max_step.copy()
                step[arm_axes] = np.minimum(step[arm_axes], 0.2 / self.control_rate_hz)
                step[gripper] = min(step[gripper], 0.35 / self.control_rate_hz)
                target[motors] += np.clip(command[motors] - previous[motors], -step[motors], step[motors])
                measured = self._measured()
                lead = stock.START_POSE_TRACKING_WINDOW_RAD
                lo = np.maximum(previous[arm_axes] - step[arm_axes], measured[arm_axes] - lead)
                hi = np.minimum(previous[arm_axes] + step[arm_axes], measured[arm_axes] + lead)
                if np.any(lo > hi):
                    self._finish_locked("执行臂实测位置已脱离跟随范围")
                    return
                target[arm_axes] = np.clip(target[arm_axes], lo, hi)
            target = np.clip(target, mapping.HARDWARE_LOWER, mapping.HARDWARE_UPPER)
            super()._publish_command(target)
            trial["last"] = target
            if trial["active"]:
                trial["hold_since"] = None
                trial["hold_target"] = None
                if trial["placing"]:
                    trial["place_sent"] += 1
                else:
                    trial["sent"] += 1
                    self._observe_grasp(trial, measured, target, now)
                    if trial["grasp_ready"]:
                        self.hold_grasp()

    return RetailBridge


class PickOrders(InferenceOrders):
    navigation_mode = "bpx_pick"
    confirmation = "confirm_bpx_pick"
    waiting_message = "等待管理员启动策略控制"
    start_phase = "BPX_START_POSE"
    start_message = "已确认，准备执行 BPX 双臂回位"
    stop_actions = dict(InferenceOrders.stop_actions, cancel="管理员已停止控制", stop_bpx_pick="管理员已停止控制")

    def __init__(self, bridge, timeout):
        super().__init__(bridge, None, timeout)
        self.bridge = bridge
        self.started = False

    def validate_order(self, order):
        super().validate_order(order)
        checkpoint = order.get("checkpoint")
        if not isinstance(checkpoint, str) or not checkpoint.startswith("pi05_bpx_"):
            raise ValueError("实机台架需要管理员启动兼容的 BPX π0.5 检查点")

    def confirmation_text(self, order):
        return ("确认底盘已固定、机械臂范围无人、急停可用。确认后先回位，再执行以下策略。\n"
                f"{ARM_LABELS[order['arm']]} · {order['checkpoint']}\n{order['prompt']}")

    def status(self):
        if self.report:
            return False, self.report["message"]
        error = self.bridge.readiness()
        return not error, error or "可接单 · BPX 单臂实机测试"

    def fail_active(self, message, phase="FAILED"):
        if self.report and self.report["phase"] not in TERMINAL and self.started:
            state = self.bridge.stop(message, fault=phase != "CANCELLED")
            self._update_metrics(state)
            if state.get("hold_sent") is False:
                message += "；请现场核对机械臂保持状态"
            self.report["pick_ended_at"] = timestamp()
        super().fail_active(message, phase)

    def _update_metrics(self, state):
        if state.get("inferences"):
            self.report.update(prompt_sent=self.order["prompt"], action_shape=[30, 23])
            if state.get("inference_ms") is not None:
                self.report["inference_ms"] = [round(state["inference_ms"], 1)]
        if "hold_sent" in state:
            self.report["hold_sent"] = state["hold_sent"]
        if self.report.get("policy_commands") != state.get("sent"):
            self.report.update(policy_commands=state.get("sent"), sequence=self.report["sequence"] + 1)

    def _accept(self, order):
        self.started = False
        super()._accept(order)

    def advance(self, controls, permit):
        try:
            if not self.started:
                self.started = True
                state = self.bridge.begin(self.order, permit)
            else:
                state = self.bridge.update(self.order["task_id"], permit)
        except (RuntimeError, ValueError) as exc:
            self.fail_active(f"BPX 实机控制中止：{exc}")
            return
        self._update_metrics(state)
        if state["stage"] == "stopped":
            self.fail_active(state.get("reason") or "BPX 已停止")
            return
        if state["stage"] == "pick" and self.report["phase"] == "BPX_START_POSE":
            self.report["pick_started_at"] = timestamp()
            self._phase("VLA_PICK", f"双臂已回位，正在执行{ARM_LABELS[self.order['arm']]}策略")
        if state["sent"] and not self.report.get("wait"):
            self._gate("confirm_pick", "确认商品已抓稳。确认后停止策略并保持夹爪当前目标。")
            self.report["sequence"] += 1
        if state["stage"] == "pick":
            if state["holding"]:
                message = "保持当前姿态，等待新的 π0.5 动作块"
            else:
                message = f"正在执行{ARM_LABELS[self.order['arm']]}抓取"
            if self.report["message"] != message:
                self._phase("VLA_PICK", message)
        for control in controls:
            if self._match(control):
                self._ack(control)
                stopped = self.bridge.stop("管理员确认已抓稳", success=True)
                self.report.update(wait=None, pick_ended_at=timestamp())
                self._update_metrics(stopped)
                if stopped.get("success") and stopped.get("hold_sent"):
                    self.report["pick_verification"] = "manual"
                    self._phase("DONE", "管理员确认抓稳，BPX 已停止策略并发送保持目标")
                else:
                    self.fail_active(stopped.get("reason") or "未确认保持命令已发布")
                return


class DeliveryOrders(PickOrders):
    navigation_mode = "bpx_delivery"
    waiting_message = "等待管理员接单"
    start_phase = "BPX_WAIT_SHELF"
    start_message = "已接单，请手动移到货架并停稳"

    def __init__(self, bridge, timeout, action_timeout):
        super().__init__(bridge, timeout)
        self.action_timeout = action_timeout

    def validate_order(self, order):
        super().validate_order(order)
        if order.get("place_prompt") != PLACE_PROMPT:
            raise ValueError("订单放置指令与配置的放置标签不一致，请核对服务端和工控机版本")

    def confirmation_text(self, order):
        return f"接单后请手动移至货架。执行臂为{ARM_LABELS[order['arm']]}。"

    def _update_metrics(self, state):
        super()._update_metrics(state)
        if state.get("place_inferences"):
            self.report["place_prompt_sent"] = self.order["place_prompt"]
        commands = state.get("place_sent") or 0
        if commands != self.report.get("place_commands", 0):
            self.report.update(place_commands=commands, sequence=self.report["sequence"] + 1)

    def advance(self, controls, permit):
        phase = self.report["phase"]
        control = next((control for control in controls if self._match(control)), None)
        if phase == "BPX_WAIT_SHELF":
            if not self.report.get("wait"):
                self.report["target"] = "shelf"
                self._gate("confirm_bpx_shelf", "请在货架旁停稳底盘并固定。确认后双臂回位，再开始单臂抓取。", "shelf")
                self.deadline = time.monotonic() + self.operator_timeout
                self._phase(phase, "请手动移到货架，停稳后确认")
            elif time.monotonic() >= self.deadline:
                self.fail_active("等待手动到达货架超时")
            elif control:
                self._ack(control)
                self.report["wait"] = None
                self._phase("BPX_START_POSE", "已确认货架到位，准备双臂回位")
            return

        try:
            if not self.started:
                state = self.bridge.begin(self.order, permit)
                self.started = True
            else:
                state = self.bridge.update(self.order["task_id"], permit)
            if state["stage"] == "stopped":
                self._update_metrics(state)
                self.fail_active(state.get("reason") or "BPX 已结束控制")
                return
            if phase == "VLA_PICK" and control:
                self._ack(control)
                state = self.bridge.hold_grasp()
                self.report["wait"] = None
                self.report["pick_verification"] = "manual"
            if phase == "VLA_PLACE" and state["stage"] == "carry":
                state = self.bridge.begin_place(self.order["place_prompt"])
        except (RuntimeError, ValueError) as exc:
            self.fail_active(f"BPX 实机控制中止：{exc}")
            return

        self._update_metrics(state)
        if state["stage"] == "stopped":
            self.fail_active(state.get("reason") or "BPX 已结束控制")
        elif state["stage"] == "carry" and phase == "VLA_PICK":
            verification = self.report.get("pick_verification") or "stable_feedback"
            message = ("检测到夹爪收拢且执行臂稳定" if verification == "stable_feedback" else "管理员确认已抓稳")
            self.report.update(grasp_held=True, pick_verification=verification, pick_ended_at=timestamp(), target="counter")
            self.deadline = time.monotonic() + self.operator_timeout
            self._gate("confirm_bpx_counter", "请现场核对物品夹稳，手动返回前台并固定底盘，然后确认开始放置。", "counter")
            self._phase("BPX_WAIT_COUNTER", f"{message}，策略已停并保持，请核对实物后手动返回前台")
        elif phase == "BPX_WAIT_COUNTER":
            if time.monotonic() >= self.deadline:
                self.fail_active("等待手动返回前台超时")
            elif control:
                self._ack(control)
                self.report["wait"] = None
                self.deadline = time.monotonic() + self.action_timeout
                self._phase("VLA_PLACE", "已确认前台到位，保持持物姿态并准备放置策略")
        elif state["stage"] == "pick":
            self._update_pick_phase(state, phase)
        elif phase == "VLA_PLACE":
            self._update_place_phase(state, control)

    def _update_pick_phase(self, state, phase):
        if phase == "BPX_START_POSE":
            self.report["pick_started_at"] = timestamp()
            self.deadline = time.monotonic() + self.action_timeout
            self._phase("VLA_PICK", f"双臂已回位，正在执行{ARM_LABELS[self.order['arm']]}抓取")
        if time.monotonic() >= self.deadline:
            self.fail_active("未检测到抓取稳定，抓取策略已停止")
            return
        if state["sent"] and not self.report.get("wait"):
            self._gate("confirm_pick", "可以人工确认已抓稳，截断策略并保持持物。", "shelf")
            self.report["sequence"] += 1
        message = "保持当前姿态，等待新的 π0.5 抓取动作" if state["holding"] else f"正在执行{ARM_LABELS[self.order['arm']]}抓取"
        if self.report["message"] != message:
            self._phase("VLA_PICK", message)

    def _update_place_phase(self, state, control):
        if control and state["place_sent"]:
            self._ack(control)
            stopped = self.bridge.stop("管理员确认物品已放稳", success=True)
            self._update_metrics(stopped)
            if stopped.get("success") and stopped.get("hold_sent"):
                self.report["wait"] = None
                self._phase("DONE", "已确认物品放稳，放置策略已停止")
            else:
                self.fail_active(stopped.get("reason") or "放置结束时未能发布保持命令")
            return
        if time.monotonic() >= self.deadline:
            self.fail_active("等待执行或确认放置超时")
            return
        if state["place_sent"] and not self.report.get("wait"):
            self._gate("confirm_bpx_place", "请观察物品已经稳定放在桌面上，再确认结束订单。", "counter")
            self.report["sequence"] += 1
        if state["stage"] == "place":
            message = "保持当前姿态，等待新的 π0.5 放置动作" if state["holding"] else f"正在执行{ARM_LABELS[self.order['arm']]}放置"
            if self.report["message"] != message:
                self._phase("VLA_PLACE", message)


def main():
    import yaml

    parser = argparse.ArgumentParser(description=__doc__)
    sources = parser.add_mutually_exclusive_group()
    sources.add_argument("--policy-config", type=Path, help="零售项目中的现场 BPX 配置副本")
    sources.add_argument("--bridge-dir", type=Path, help="兼容旧用法，仅从指定目录读取已验收的配置")
    parser.add_argument("--config", type=Path, default=ROOT / "config.lan.yaml")
    parser.add_argument("--command-topic", choices=(RETAIL_COMMAND_TOPIC,))
    parser.add_argument("--base-secured", action="store_true", help="现场已固定底盘并隔离其驱动")
    parser.add_argument("--manual-delivery", action="store_true", help="分段调试，手动推行并在货架和前台停稳后确认")
    parser.add_argument("--waist-secured", action="store_true", help="Eyou 未上电且腰部已机械固定在现有 BPX 配置姿态")
    parser.add_argument("--check", action="store_true", help="检查依赖和配置，随后退出")
    args = parser.parse_args()
    if not args.check and not args.base_secured:
        parser.error("实机启动需要现场确认并指定 --base-secured")
    if args.manual_delivery and args.command_topic != RETAIL_COMMAND_TOPIC:
        parser.error("分段实机调试请用 start_bpx_retail.py 启动，使用隔离的电机命令话题")
    try:
        import cv2  # Verify the operator's installed preview dependency before startup.

        sys.path.insert(0, str(BUNDLED_BPX))
        import bpx_policy_bridge as stock

        config_path = args.policy_config or BUNDLED_BPX / "config" / "bpx_policy.json"
        if args.bridge_dir:
            config_path = args.bridge_dir / "config" / "bpx_policy.json"
        config = stock.load_config(config_path.resolve())
        if not args.policy_config and not args.bridge_dir:
            config["publish_commands"] = True
        config.pop("control_socket", None)
        if args.command_topic:
            config["topics"]["command"] = args.command_topic
        retail = yaml.safe_load(args.config.resolve().read_text(encoding="utf-8"))
        if args.manual_delivery:
            action_timeout = float(retail["pick"]["timeout_seconds"])
            if not stock.np.isfinite(action_timeout) or action_timeout <= 0:
                raise ValueError("pick.timeout_seconds 必须为正数")
        if (stock.bpx_mapping.HARDWARE_DIM, stock.bpx_mapping.MODEL_DIM, config["action_horizon"]) != (21, 23, 30):
            raise ValueError("此模式需要一代 BPX 的 21 电机与 30×23 策略映射")
        for arm, indices in ARM_MOTORS.items():
            if tuple(stock.bpx_mapping.COMMAND_NAMES[i] for i in indices) != ARM_COMMAND_NAMES[arm]:
                raise ValueError(f"原 BPX 桥的{ARM_LABELS[arm]}命令顺序与一代设备不符")
        if not config["publish_commands"]:
            raise ValueError("原 BPX 配置为 DRY-RUN，请核对现场已验收的实机配置")
        if (config["server_host"], config["server_port"]) != (retail["vla"]["host"], retail["vla"]["port"]):
            raise ValueError("BPX 桥和零售配置的 OpenPI 地址不同")
        stock.load_start_pose(config)
        if args.check:
            print(f"零售 BPX 依赖、起始姿态及 OpenPI 地址检查通过 · {cv2.__version__}")
            return
        require_ros_master()
        publishers, subscribers, services = stock.rosgraph.Master("/retail_bpx_preflight").getSystemState()
        bridge_nodes = {"/openpi_bpx_policy_bridge", "/retail_bpx_policy_bridge"}
        if any(bridge_nodes.intersection(nodes) for _, nodes in publishers + subscribers + services):
            raise RuntimeError("ROS 中已有 BPX 策略桥，请先结束该进程后再启动")
        bridge = make_bridge(stock)(config, args.waist_secured)
        if args.manual_delivery:
            orders = DeliveryOrders(bridge, retail["operator_timeout_seconds"], action_timeout)
        else:
            orders = PickOrders(bridge, retail["operator_timeout_seconds"])
        monitor(bridge, retail, orders=orders)
    except (OSError, TypeError, ValueError, RuntimeError, KeyError, ImportError) as exc:
        parser.exit(1, f"BPX 实机订单进程未启动：{exc}\n")


if __name__ == "__main__":
    main()
