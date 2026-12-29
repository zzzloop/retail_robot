"""Read BPX ROS1 sensors and optionally request one OpenPI chunk. Never publish commands."""

import argparse
import json
import math
import os
import socket
import sys
import threading
import time
from pathlib import Path
from xml.parsers.expat import ExpatError
from xmlrpc.client import Error as XmlRpcError, ServerProxy, Transport

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from vla.client import ARMS, PROMPTS, validate_prompt


CAMERAS = ("left_eye", "left_wrist", "right_wrist")
ARM_MOTORS = {"left": [3, 4, 5, 6, 13, 14, 15, 19], "right": [7, 8, 9, 10, 16, 17, 18, 20]}
JOINTS = {"eyou": 3, "damiao": 8, "feetech": 10}
SHAPE = (360, 640, 3)
ROS_MASTER_TIMEOUT_SEC = 2.0

# Observation defaults from the desktop BPX bridge. Older deployed JSON files
# store only overrides, so reading them directly misses these values.
OBSERVATION_DEFAULTS = {
    "require_eyou_feedback": False,
    "frozen_waist_position": [0.0, 0.0, 0.0],
    "sensor_timeout_sec": 0.5,
    "max_image_skew_sec": 0.2,
    "max_feedback_skew_sec": 0.2,
    "topics": {
        "left_eye": "/data/left_eye_image",
        "left_wrist": "/data/left_wrist_image",
        "right_wrist": "/data/right_wrist_image",
        "feedback_eyou": "/feedback_eyou_joint_states",
        "feedback_damiao": "/feedback_damiao_joint_states",
        "feedback_feetech": "/feedback_feetech_joint_states",
    },
}


def load_observation_config(path, mapping):
    saved = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(saved, dict) or not isinstance(saved.get("topics", {}), dict):
        raise ValueError("BPX 运行配置与 topics 须为 JSON 对象")
    config = {**OBSERVATION_DEFAULTS, **saved}
    config["topics"] = {**OBSERVATION_DEFAULTS["topics"], **saved.get("topics", {})}
    for key in ("sensor_timeout_sec", "max_image_skew_sec", "max_feedback_skew_sec"):
        value = float(config[key])
        if not math.isfinite(value) or value <= 0:
            raise ValueError("无效的 BPX 配置：" + key)
        config[key] = value
    if type(config["require_eyou_feedback"]) is not bool:
        raise ValueError("require_eyou_feedback 须为布尔值")
    waist = config["frozen_waist_position"]
    if (not isinstance(waist, list) or len(waist) != JOINTS["eyou"]
            or any(type(q) not in (int, float) or not math.isfinite(q) for q in waist)):
        raise ValueError("frozen_waist_position 须包含三个有限数值")
    limits = zip(waist, mapping.HARDWARE_LOWER, mapping.HARDWARE_UPPER)
    if any(not low <= q <= high for q, low, high in limits):
        raise ValueError("固定腰部姿态超出 BPX 限位")
    return config


class Snapshot:
    def __init__(self, config, decode_rgb):
        self.config = config
        self.decode_rgb = decode_rgb
        self.lock = threading.Lock()
        self.samples = {}
        self.reasons = {}
        self.feedback_keys = ("eyou", "damiao", "feetech") if config["require_eyou_feedback"] else ("damiao", "feetech")

    def receive(self, message, key):
        now = time.monotonic()
        try:
            if key in CAMERAS:
                value = self.decode_rgb(message, SHAPE)
            else:
                value = tuple(message.position)
                if len(value) != JOINTS[key] or not all(math.isfinite(q) for q in value):
                    raise ValueError("关节反馈数量或数值无效")
        except (ValueError, TypeError, AttributeError) as exc:
            with self.lock:
                self.reasons[key] = str(exc)
                self.samples.pop(key, None)
            return
        with self.lock:
            self.reasons.pop(key, None)
            self.samples[key] = (now, value)

    def read_previews(self):
        with self.lock:
            now = time.monotonic()
            return {key: value for key, (observed, value) in self.samples.items()
                    if key in CAMERAS and now - observed <= self.config["sensor_timeout_sec"]}

    def read(self):
        with self.lock:
            samples = self.samples.copy()
            reasons = self.reasons.copy()
        now = time.monotonic()
        fresh = {k: v for k, v in samples.items() if now - v[0] <= self.config["sensor_timeout_sec"]}
        missing = [key for key in CAMERAS + self.feedback_keys if key not in fresh]
        if missing:
            raise RuntimeError("缺失或过期：" + ", ".join(missing) + (" " + str(reasons) if reasons else ""))
        for keys, limit in ((CAMERAS, "max_image_skew_sec"), (self.feedback_keys, "max_feedback_skew_sec")):
            times = [fresh[key][0] for key in keys]
            if max(times) - min(times) > self.config[limit]:
                raise RuntimeError(f"{', '.join(keys)} 到达时间差超过 {self.config[limit]:g} 秒")
        return {key: sample[1] for key, sample in fresh.items()}


class MasterTransport(Transport):
    def make_connection(self, host):
        connection = super().make_connection(host)
        connection.timeout = ROS_MASTER_TIMEOUT_SEC
        return connection


def require_ros_master():
    from rosgraph import get_master_uri

    uri = get_master_uri()
    try:
        with ServerProxy(uri, transport=MasterTransport()) as master:
            code, message, _ = master.getPid("/retail_bpx_check")
        if code != 1:
            raise ValueError(message)
    except (OSError, ValueError, XmlRpcError, ExpatError) as exc:
        raise RuntimeError(
            f"无法连接 ROS1 master {uri}（{exc}）。"
            "请在工控机用原 BPX 控制台启动硬件栈，并用 rostopic list 核对该终端的 ROS_MASTER_URI。"
        ) from exc


def read_bridge_status():
    if not hasattr(os, "getuid") or not hasattr(socket, "AF_UNIX"):
        raise RuntimeError("请在运行原 BPX 控制桥的 Linux 工控机执行 --bridge-status")
    retail_path = Path(f"/tmp/retail-bpx-control-{os.getuid()}.sock")
    path = str(retail_path) if retail_path.is_socket() else f"/tmp/openpi-bpx-control-{os.getuid()}.sock"
    try:
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as client:
            client.settimeout(2.0)
            client.connect(path)
            client.sendall(b'{"command":"status"}\n')
            with client.makefile("rb") as response:
                payload = json.loads(response.readline(64 * 1024))
    except (OSError, ValueError) as exc:
        raise RuntimeError(f"无法读取 BPX 控制桥状态 {path}（{exc}）。请查看原控制台的 OpenPI 策略控制桥是否运行。") from exc
    if not isinstance(payload, dict) or not payload.get("ok") or not isinstance(payload.get("status"), dict):
        raise RuntimeError("BPX 控制桥未返回有效状态")
    status = payload["status"]
    report = {key: status.get(key) for key in (
        "mode", "server", "network_connected", "network_error", "fault", "command_conflicts", "publisher_check_error",
        "retail_wait_reason",
    )}
    sensors = status.get("sensors") or {}
    report["sensors"] = {key: sensors.get(key) for key in (
        "ready", "missing", "stale", "eyou_required", "image_skew_sec", "feedback_skew_sec", "feetech_mask",
        "waist_command_isolated",
    )}
    return report


def capture(config, timeout, decode_rgb, consume=None):
    import rospy
    from sensor_msgs.msg import Image, JointState

    require_ros_master()
    rospy.init_node("retail_bpx_check", anonymous=True)
    buffer = Snapshot(config, decode_rgb)
    subscriptions = []
    deadline = time.monotonic() + timeout
    try:
        for key in (*CAMERAS, *JOINTS):
            camera = key in CAMERAS
            topic = config["topics"][key if camera else "feedback_" + key]
            subscriptions.append(rospy.Subscriber(
                topic, Image if camera else JointState, buffer.receive, callback_args=key,
                queue_size=1, buff_size=2 ** 20 if camera else 65536,
            ))
        while not rospy.is_shutdown():
            try:
                samples = buffer.read()
            except RuntimeError:
                if time.monotonic() >= deadline:
                    raise
                time.sleep(0.03)
            else:
                return consume(buffer) if consume else samples
        raise RuntimeError("ROS 已关闭")
    finally:
        for subscription in subscriptions:
            subscription.unregister()


def check_chunk(actions, arm, waist, measured, mapping):
    import numpy as np

    chunk = np.asarray(actions)
    if chunk.shape != (30, 23) or chunk.dtype.kind != "f" or not np.isfinite(chunk).all():
        raise ValueError("策略输出须为有限浮点数，形状应为 (30, 23)")
    active = ARM_MOTORS[arm]
    targets = np.stack([mapping.model_action_to_hardware_target(action, waist) for action in chunk])
    if targets.shape != (30, 21) or not np.isfinite(targets).all():
        raise ValueError("BPX 电机映射无效")
    selected = targets[:, active]
    if np.any(selected < mapping.HARDWARE_LOWER[active]) or np.any(selected > mapping.HARDWARE_UPPER[active]):
        raise ValueError("所选臂或夹爪的预测超出 BPX 硬件限位")
    return {"action_shape": list(chunk.shape), "motor_shape": list(targets.shape),
            "selected_motor_indices": active,
            "first_step_max_delta_rad": float(np.max(np.abs(selected[0] - measured[active])))}


def check(args):
    import yaml

    # The existing Noetic installation owns its image decoder, calibration and wire codec.
    bridge = args.bridge_dir.expanduser()
    path = bridge / "config" / "bpx_policy.json"
    if not path.is_file():
        raise FileNotFoundError("找不到 BPX 运行配置，请核对 --bridge-dir 和 " + str(path))
    sys.path.insert(0, str(bridge / "scripts" if (bridge / "scripts").is_dir() else bridge))
    import bpx_mapping
    from ros_image import image_message_to_rgb

    config = load_observation_config(path, bpx_mapping)
    settings = yaml.safe_load(args.config.read_text(encoding="utf-8"))
    vla = settings["vla"]
    order_mode = getattr(args, "order_inference", False)
    client = None
    if args.infer or order_mode:
        from openpi_websocket_client import OpenPiWebsocketClient

        if (vla["state_dim"], vla["action_dim"], vla["action_horizon"]) != (23, 23, 30):
            raise ValueError("请核对一代 BPX 的 23 维状态、23 维动作和 30 步预测")
        if vla["scheme"] != "ws":
            raise ValueError("此检查使用一代 BPX 的 ws 客户端")
        client = OpenPiWebsocketClient(vla["host"], vla["port"], 3.0, vla["inference_timeout_seconds"])

    def inspect(read, order=None):
        if client:
            client.connect()
        samples = read()
        waist = samples["eyou"] if "eyou" in samples else config["frozen_waist_position"]
        measured = bpx_mapping.hardware_feedback_vector(waist, samples["damiao"], samples["feetech"])
        qpos = bpx_mapping.hardware_feedback_to_model_qpos(waist, samples["damiao"], samples["feetech"])
        report = {"cameras": {k: list(samples[k].shape) for k in CAMERAS},
                  "waist_source": "feedback" if "eyou" in samples else "configured_frozen_position",
                  "qpos_shape": list(qpos.shape), "gripper_angles_rad": measured[19:21].tolist(),
                  "motion_commands_sent": 0}
        if client:
            product, arm, prompt = (order["product_id"], order["arm"], order["prompt"]) if order else (
                args.infer, args.arm, PROMPTS[args.infer][args.arm])
            prompt = validate_prompt(product, arm, prompt)
            started = time.monotonic()
            result = client.infer({"images": {k: samples[k] for k in CAMERAS}, "qpos": qpos, "prompt": prompt})
            report.update(prompt=prompt, inference_ms=round((time.monotonic() - started) * 1000, 1))
            report.update(check_chunk(result["actions"], arm, waist, measured, bpx_mapping))
            report["policy_endpoint"] = f"{vla['host']}:{vla['port']}"
        return report

    try:
        if args.monitor or order_mode:
            from bpx_monitor import monitor

            capture(config, args.timeout, image_message_to_rgb,
                    lambda buffer: monitor(buffer, settings, inspect if client else None, order_mode))
            return None
        return inspect(lambda: capture(config, args.timeout, image_message_to_rgb))
    finally:
        if client:
            client.close()


def main():
    parser = argparse.ArgumentParser(description="BPX ROS1 只读观测和单次推理检查")
    parser.add_argument("--bridge-dir", type=Path, default=ROOT / "bpx")
    parser.add_argument("--config", type=Path, default=ROOT / "config.lan.yaml")
    parser.add_argument("--timeout", type=float, default=10.0)
    parser.add_argument("--infer", choices=tuple(PROMPTS))
    parser.add_argument("--arm", choices=ARMS)
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--monitor", action="store_true", help="持续向零售管理页发送预览，指定 --infer 时额外执行一次只读推理")
    modes.add_argument("--order-inference", action="store_true", help="上报相机预览，接收订单并在管理员确认后运行一次只读推理")
    modes.add_argument("--bridge-status", action="store_true", help="只读查看原 BPX 控制台的网络和传感器状态")
    args = parser.parse_args()
    if (args.bridge_status or args.order_inference) and (args.infer or args.arm):
        parser.error("--bridge-status 和 --order-inference 不与 --infer 或 --arm 合用")
    if bool(args.infer) != bool(args.arm):
        parser.error("单次推理需要同时指定 --infer 商品ID 和 --arm left/right")
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error("传感器等待时间须为有限正数")
    try:
        report = read_bridge_status() if args.bridge_status else check(args)
        if report is not None:
            print(json.dumps(report, ensure_ascii=False, indent=2))
    except Exception as exc:
        parser.exit(1, f"BPX 检查失败，{type(exc).__name__}: {exc}\n")


if __name__ == "__main__":
    main()
