"""Process confirmed, inference-only orders in the BPX ROS1 monitor."""

from concurrent.futures import ThreadPoolExecutor
from datetime import datetime, timezone
from time import monotonic
from uuid import uuid4

from vla.client import ARMS, validate_prompt


TERMINAL = {"DONE", "FAILED", "CANCELLED"}


def timestamp():
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds")


class InferenceOrders:
    navigation_mode = "fixed"
    confirmation = "confirm_inference"
    confirmation_label = "确认采集当前三路相机和关节状态，并运行一次 π0.5 只读推理？"
    waiting_message = "等待管理员确认 π0.5 只读推理"
    start_phase = "VLA_INFERENCE"
    start_message = "已确认，正在调用 π0.5 只读推理"
    stop_actions = {"pause": "管理员已终止本次订单", "cancel": "管理员已终止本次订单"}

    def __init__(self, buffer, infer, operator_timeout):
        self.buffer = buffer
        self.infer = infer
        self.operator_timeout = operator_timeout
        self.executor = ThreadPoolExecutor(max_workers=1) if infer else None
        self.future = None
        self.report = None
        self.order = None
        self.deadline = 0.0

    def status(self):
        if self.report:
            return False, self.report["message"]
        if self.future is not None and not self.future.done():
            return False, "等待前一条只读请求结束"
        try:
            self.buffer.read()
        except RuntimeError as exc:
            return False, str(exc)
        return True, "可接单 · 等待管理员确认后调用 π0.5"

    def _phase(self, phase, message):
        self.report.update(phase=phase, message=message, sequence=self.report["sequence"] + 1)
        self.report["events"].append({"at": timestamp(), "message": message})

    def fail_active(self, message, phase="FAILED"):
        if self.report and self.report["phase"] not in TERMINAL:
            self.report.update(wait=None, error=message)
            self._phase(phase, message)

    def _accept(self, order):
        arm = order.get("arm")
        self.report = {"task_id": order["task_id"], "arm": arm if arm in ARMS else None,
                       "sequence": 0, "step": 0, "target": "fixed", "phase": "WAITING_OPERATOR",
                       "message": "", "ack_controls": [], "operator_actions": [], "events": [],
                       "inference_ms": []}
        self.order = order
        try:
            self.validate_order(order)
        except (KeyError, ValueError) as exc:
            self.fail_active(str(exc))
            return
        self.deadline = monotonic() + self.operator_timeout
        self._gate(self.confirmation, self.confirmation_text(order))
        self._phase("WAITING_OPERATOR", self.waiting_message)

    def confirmation_text(self, order):
        return self.confirmation_label

    def validate_order(self, order):
        if (order.get("navigation_mode") != self.navigation_mode or order.get("simulation") is not False
                or order.get("station_id") != "fixed"):
            raise ValueError("订单模式与当前 BPX 工控机配置不一致")
        validate_prompt(order["product_id"], order["arm"], order["prompt"])

    def _gate(self, command, label, station_id="fixed"):
        self.report["wait"] = {"command": command, "station_id": station_id, "gate_id": uuid4().hex, "label": label}

    def _match(self, control):
        gate = self.report.get("wait")
        return gate and (control["action"], control.get("gate_id"), control.get("station_id")) == (
            gate["command"], gate["gate_id"], gate["station_id"])

    def _ack(self, control):
        command_id = control["command_id"]
        self.report["ack_controls"].append(command_id)
        self.report["operator_actions"].append(
            {"at": timestamp(), "action": control["action"], "gate_id": control.get("gate_id"),
             "station_id": control.get("station_id")}
        )

    def receive(self, reply, permit=None):
        if self.report and reply.get("terminal_ack") == self.report["task_id"]:
            if self.report["phase"] in TERMINAL:
                self.report = self.order = None
        if not reply.get("accepted"):
            raise RuntimeError("零售服务拒绝当前工控机任务")
        if not self.report:
            if self.future is not None and self.future.done():
                self.future = None
            if reply.get("assignment") and self.future is None:
                self._accept(reply["assignment"])
            else:
                return
        phase = self.report["phase"]
        if phase in TERMINAL:
            return
        controls = [control for control in reply.get("controls", [])
                    if control["task_id"] == self.report["task_id"]
                    and control["command_id"] not in self.report["ack_controls"]]
        for control in controls:
            message = self.stop_actions.get(control["action"])
            if message:
                self._ack(control)
                self.fail_active(message, "CANCELLED")
                return

        if phase == "WAITING_OPERATOR":
            if monotonic() >= self.deadline:
                self.fail_active("等待管理员确认超时")
                return
            for control in controls:
                if self._match(control):
                    self._ack(control)
                    self.report["wait"] = None
                    self._phase(self.start_phase, self.start_message)
                    return
            return

        self.advance(controls, permit)

    def advance(self, controls, permit):
        if self.future is None:
            # Wait for the server to acknowledge the transition before sending observations.
            self.future = self.executor.submit(self.infer, self.buffer.read, self.order)
        elif self.future.done():
            try:
                result = self.future.result()
            except Exception as exc:
                self.fail_active(f"π0.5 只读推理失败：{exc}")
            else:
                elapsed = result["inference_ms"]
                self.report.update(prompt_sent=result["prompt"], action_shape=result["action_shape"],
                                   inference_ms=[elapsed])
                self._phase("DONE", f"π0.5 只读推理通过 · 30×23 · {elapsed:g} ms")

    def close(self):
        if self.executor is not None:
            self.executor.shutdown()
