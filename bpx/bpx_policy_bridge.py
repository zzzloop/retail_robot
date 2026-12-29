#!/usr/bin/env python3
"""ROS1 bridge between BPX sensors/motors and a remote OpenPI policy server.

The process always starts disabled.  Starting the process never starts model
inference and never publishes motor commands.  A separate authenticated local
control surface must issue an explicit enable command through the Unix socket.
"""

from __future__ import annotations

import collections
import json
import logging
import logging.handlers
import os
import socket
import threading
import time
from pathlib import Path
from typing import Any, Dict, Optional, Tuple

import numpy as np
import rosgraph
import rospy
from sensor_msgs.msg import Image, JointState

import bpx_mapping
from bpx_prompt import normalize_prompt
from openpi_websocket_client import OpenPiWebsocketClient
from ros_image import image_message_to_rgb


REQUIRED_IMAGE_SHAPE = (360, 640, 3)
IMAGE_KEYS = ("left_eye", "left_wrist", "right_wrist")
FEEDBACK_KEYS = ("eyou", "damiao", "feetech")
START_POSE_TRACKING_WINDOW_RAD = 0.04
START_POSE_SETTLE_SEC = 0.30


def _ema(previous: Optional[float], sample: float, alpha: float = 0.2) -> float:
    """Return a small exponential moving average for live diagnostics."""
    return float(sample) if previous is None else float((1.0 - alpha) * previous + alpha * sample)


def _finite_timing(values: Any) -> Dict[str, float]:
    if not isinstance(values, dict):
        return {}
    result: Dict[str, float] = {}
    for key, value in values.items():
        if isinstance(value, (int, float)) and np.isfinite(value):
            result[str(key)] = float(value)
    return result


DEFAULT_CONFIG: Dict[str, Any] = {
    "server_host": "192.168.50.227",
    "server_port": 23789,
    "prompt": "Place all the colored blocks on the table into the bucket.",
    "publish_commands": False,
    "require_eyou_feedback": False,
    "frozen_waist_position": [0.0, 0.0, 0.0],
    "control_rate_hz": 30.0,
    "replan_interval_steps": 5,
    "handoff_blend_steps": 5,
    "action_horizon": 30,
    "sensor_timeout_sec": 0.5,
    "max_image_skew_sec": 0.2,
    "max_feedback_skew_sec": 0.2,
    "connect_timeout_sec": 3.0,
    "inference_timeout_sec": 8.0,
    "reconnect_interval_sec": 2.0,
    "start_pose_file": "start_pose.json",
    "topics": {
        "left_eye": "/data/left_eye_image",
        "left_wrist": "/data/left_wrist_image",
        "right_wrist": "/data/right_wrist_image",
        "feedback_eyou": "/feedback_eyou_joint_states",
        "feedback_damiao": "/feedback_damiao_joint_states",
        "feedback_feetech": "/feedback_feetech_joint_states",
        "command": "/command_joint_states",
    },
}


def _deep_merge(base: Dict[str, Any], override: Dict[str, Any]) -> Dict[str, Any]:
    result = dict(base)
    for key, value in override.items():
        if isinstance(value, dict) and isinstance(result.get(key), dict):
            result[key] = _deep_merge(result[key], value)
        else:
            result[key] = value
    return result


def load_config(path: Path) -> Dict[str, Any]:
    with path.open("r", encoding="utf-8") as handle:
        loaded = json.load(handle)
    if not isinstance(loaded, dict):
        raise ValueError("configuration root must be an object")
    config = _deep_merge(DEFAULT_CONFIG, loaded)
    config["server_host"] = os.environ.get("OPENPI_SERVER_HOST", str(config["server_host"]))
    config["server_port"] = int(os.environ.get("OPENPI_SERVER_PORT", config["server_port"]))
    config["prompt"] = normalize_prompt(config["prompt"])
    if not config["server_host"]:
        raise ValueError("server_host must not be empty")
    if float(config["control_rate_hz"]) <= 0:
        raise ValueError("control_rate_hz must be positive")
    if int(config["replan_interval_steps"]) <= 0:
        raise ValueError("replan_interval_steps must be positive")
    if int(config["action_horizon"]) != 30:
        raise ValueError("this trained BPX policy requires action_horizon=30")
    if int(config["replan_interval_steps"]) > int(config["action_horizon"]):
        raise ValueError("replan_interval_steps must not exceed action_horizon")
    if not 0 <= int(config["handoff_blend_steps"]) <= int(config["action_horizon"]):
        raise ValueError("handoff_blend_steps must be between zero and action_horizon")
    if not isinstance(config["require_eyou_feedback"], bool):
        raise ValueError("require_eyou_feedback must be boolean")
    frozen_waist = np.asarray(config["frozen_waist_position"], dtype=np.float64)
    if frozen_waist.shape != (3,) or not np.isfinite(frozen_waist).all():
        raise ValueError("frozen_waist_position must contain three finite values")
    if np.any(frozen_waist < bpx_mapping.HARDWARE_LOWER[:3]) or np.any(
        frozen_waist > bpx_mapping.HARDWARE_UPPER[:3]
    ):
        raise ValueError("frozen_waist_position exceeds the three waist limits")
    for key in (
        "sensor_timeout_sec",
        "max_image_skew_sec",
        "max_feedback_skew_sec",
        "connect_timeout_sec",
        "inference_timeout_sec",
        "reconnect_interval_sec",
    ):
        if not np.isfinite(float(config[key])) or float(config[key]) <= 0:
            raise ValueError("{} must be finite and positive".format(key))
    config["frozen_waist_position"] = frozen_waist.tolist()
    config["_config_dir"] = str(path.resolve().parent)
    return config


def load_start_pose(config: Dict[str, Any]) -> Dict[str, Any]:
    path = Path(str(config["start_pose_file"]))
    if not path.is_absolute():
        path = Path(str(config["_config_dir"])) / path
    with path.open("r", encoding="utf-8") as handle:
        pose = json.load(handle)
    if not isinstance(pose, dict):
        raise ValueError("start pose configuration root must be an object")
    if tuple(pose.get("names", ())) != bpx_mapping.COMMAND_NAMES:
        raise ValueError("start pose names must exactly match the 21-motor command contract")
    position = np.asarray(pose.get("position"), dtype=np.float64)
    velocity = np.asarray(pose.get("max_velocity_rad_s"), dtype=np.float64)
    if position.shape != (bpx_mapping.HARDWARE_DIM,) or not np.isfinite(position).all():
        raise ValueError("start pose position must contain 21 finite values")
    if velocity.shape != (bpx_mapping.HARDWARE_DIM,) or not np.isfinite(velocity).all() or np.any(velocity <= 0):
        raise ValueError("start pose max_velocity_rad_s must contain 21 positive finite values")
    if np.any(position < bpx_mapping.HARDWARE_LOWER) or np.any(position > bpx_mapping.HARDWARE_UPPER):
        raise ValueError("start pose exceeds physical joint limits")
    for key in ("position_tolerance_rad", "timeout_scale", "timeout_margin_sec"):
        if not np.isfinite(float(pose[key])) or float(pose[key]) <= 0:
            raise ValueError("start pose {} must be finite and positive".format(key))
    pose["position"] = position.tolist()
    pose["max_velocity_rad_s"] = velocity.tolist()
    pose["_path"] = str(path)
    return pose


class BpxPolicyBridge:
    def __init__(self, config: Dict[str, Any], force_dry_run: bool = False) -> None:
        self.config = config
        self.publish_commands = bool(config["publish_commands"]) and not force_dry_run
        self.control_rate_hz = float(config["control_rate_hz"])
        self.replan_interval_steps = int(config["replan_interval_steps"])
        self.handoff_blend_steps = int(config["handoff_blend_steps"])
        self.action_horizon = int(config["action_horizon"])
        self.sensor_timeout_sec = float(config["sensor_timeout_sec"])
        self.max_image_skew_sec = float(config["max_image_skew_sec"])
        self.max_feedback_skew_sec = float(config["max_feedback_skew_sec"])
        self.require_eyou_feedback = bool(config["require_eyou_feedback"])
        self.required_feedback_keys = FEEDBACK_KEYS if self.require_eyou_feedback else ("damiao", "feetech")
        self.frozen_waist_position = np.asarray(config["frozen_waist_position"], dtype=np.float64)
        self.prompt = normalize_prompt(config["prompt"])
        self.topics = dict(config["topics"])
        self.start_pose_config = load_start_pose(config)
        self.start_pose_target = np.asarray(self.start_pose_config["position"], dtype=np.float64)
        self.start_pose_max_step = (
            np.asarray(self.start_pose_config["max_velocity_rad_s"], dtype=np.float64) / self.control_rate_hz
        )
        self.start_pose_tolerance = float(self.start_pose_config["position_tolerance_rad"])

        rospy.init_node("retail_bpx_policy_bridge", anonymous=False)
        self.lock = threading.RLock()
        self.shutdown_event = threading.Event()
        self.inference_event = threading.Event()

        self.images: Dict[str, np.ndarray] = {}
        self.image_times: Dict[str, float] = {}
        self.image_period_ema_ms: Dict[str, float] = {}
        self.image_callback_ema_ms: Dict[str, float] = {}
        self.feedback: Dict[str, np.ndarray] = {}
        self.feedback_times: Dict[str, float] = {}
        self.feedback_period_ema_ms: Dict[str, float] = {}
        self.feedback_callback_ema_ms: Dict[str, float] = {}

        self.enabled = False
        self.generation = 0
        self.fault = ""
        self.network_connected = False
        self.network_error = ""
        self.inference_inflight = False
        self.last_runtime_error_kind = ""
        self.last_runtime_error = ""
        self.last_runtime_error_unix: Optional[float] = None
        self.diagnostics_file = str(
            Path(os.environ.get("ROS_HOME", str(Path.home() / ".ros")))
            / "bpx_policy_diagnostics" / "bridge.jsonl"
        )
        self.pending_chunk: Optional[np.ndarray] = None
        self.pending_observation_step: Optional[int] = None
        self.pending_observation_time: Optional[float] = None
        self.active_chunk: Optional[np.ndarray] = None
        self.active_index = 0
        self.policy_step_count = 0
        self.last_scheduled_policy_step: Optional[int] = None
        self.inference_started_at: Optional[float] = None
        self.last_handoff_delay_steps: Optional[int] = None
        self.handoff_count = 0
        self.transient_hold_reason = ""
        self.transient_hold_count = 0
        self.inference_gap_started: Optional[float] = None
        self.inference_gap_hold_count = 0
        self.max_inference_gap_ms = 0.0
        self.start_pose_active = False
        self.start_pose_started_at: Optional[float] = None
        self.start_pose_deadline: Optional[float] = None
        self.start_pose_progress = 0.0
        self.start_pose_publish_count = 0
        self.start_pose_last_max_error_rad: Optional[float] = None
        self.start_pose_worst_joint = ""
        self.start_pose_phase = "idle"
        self.start_pose_reference: Optional[np.ndarray] = None
        self.start_pose_settle_started_at: Optional[float] = None
        self.start_pose_settle_feedback_times: Optional[Tuple[float, float]] = None
        self.start_pose_initial_delta = np.zeros(bpx_mapping.HARDWARE_DIM, dtype=np.float64)
        self.last_command: Optional[np.ndarray] = None
        self.last_inference_ms: Optional[float] = None
        self.last_server_inference_ms: Optional[float] = None
        self.last_client_timing: Dict[str, float] = {}
        self.last_server_timing: Dict[str, float] = {}
        self.timing_samples = collections.deque(maxlen=120)
        self.last_inference_request_started: Optional[float] = None
        self.inference_request_period_ema_ms: Optional[float] = None
        self.last_observation_to_action_ms: Optional[float] = None
        self.inference_count = 0
        self.publish_count = 0
        self.last_chunk_time: Optional[float] = None
        self.last_control_tick: Optional[float] = None
        self.control_period_ema_ms: Optional[float] = None
        self.last_command_publish_time: Optional[float] = None
        self.command_publish_period_ema_ms: Optional[float] = None
        self.last_publish_call_ms: Optional[float] = None
        self.hard_limit_clip_by_motor = np.zeros(bpx_mapping.HARDWARE_DIM, dtype=np.int64)
        self.chunk_reject_count = 0
        self.last_safety_intervention = ""
        self.command_conflicts = []
        self.publisher_check_error = "publisher check has not completed"

        self.client = OpenPiWebsocketClient(
            host=str(config["server_host"]),
            port=int(config["server_port"]),
            connect_timeout_sec=float(config["connect_timeout_sec"]),
            inference_timeout_sec=float(config["inference_timeout_sec"]),
        )

        self.command_publisher = rospy.Publisher(self.topics["command"], JointState, queue_size=1)
        self.subscribers = [
            rospy.Subscriber(
                self.topics["left_eye"], Image, self._image_callback, callback_args="left_eye", queue_size=1
            ),
            rospy.Subscriber(
                self.topics["left_wrist"], Image, self._image_callback, callback_args="left_wrist", queue_size=1
            ),
            rospy.Subscriber(
                self.topics["right_wrist"], Image, self._image_callback, callback_args="right_wrist", queue_size=1
            ),
            rospy.Subscriber(
                self.topics["feedback_eyou"],
                JointState,
                self._feedback_callback,
                callback_args=("eyou", 3),
                queue_size=1,
            ),
            rospy.Subscriber(
                self.topics["feedback_damiao"],
                JointState,
                self._feedback_callback,
                callback_args=("damiao", 8),
                queue_size=1,
            ),
            rospy.Subscriber(
                self.topics["feedback_feetech"],
                JointState,
                self._feedback_callback,
                callback_args=("feetech", 10),
                queue_size=1,
            ),
        ]

        socket_path = str(config.get("control_socket", "")).strip()
        self.control_socket_path = socket_path or "/tmp/retail-bpx-control-{}.sock".format(os.getuid())
        self.control_socket: Optional[socket.socket] = None

        rospy.on_shutdown(self.shutdown)
        threading.Thread(target=self._network_loop, daemon=True, name="openpi-network").start()
        threading.Thread(target=self._control_loop, daemon=True, name="openpi-control").start()
        threading.Thread(target=self._control_socket_loop, daemon=True, name="openpi-local-api").start()
        threading.Thread(target=self._publisher_watchdog_loop, daemon=True, name="openpi-publisher-watchdog").start()
        threading.Thread(target=self._diagnostics_loop, daemon=True, name="openpi-diagnostics").start()

        rospy.loginfo("=" * 72)
        rospy.loginfo("OpenPI BPX ROS1 bridge started in DISABLED state")
        rospy.loginfo("Policy server: %s:%d", config["server_host"], config["server_port"])
        rospy.loginfo("Hardware publishing: %s", "ARMED BY WEB BUTTON" if self.publish_commands else "DRY-RUN ONLY")
        rospy.loginfo("Control socket: %s", self.control_socket_path)
        rospy.loginfo("No inference or motor command will occur before explicit enable")
        rospy.loginfo("=" * 72)

    def _image_callback(self, message: Image, key: str) -> None:
        callback_started = time.monotonic()
        try:
            image = image_message_to_rgb(message, REQUIRED_IMAGE_SHAPE)
        except (ValueError, TypeError, AttributeError) as exc:
            rospy.logerr_throttle(2.0, "%s image conversion failed: %s", key, exc)
            return
        received_at = time.monotonic()
        with self.lock:
            previous = self.image_times.get(key)
            if previous is not None and received_at > previous:
                self.image_period_ema_ms[key] = _ema(
                    self.image_period_ema_ms.get(key), (received_at - previous) * 1000.0
                )
            self.image_callback_ema_ms[key] = _ema(
                self.image_callback_ema_ms.get(key), (received_at - callback_started) * 1000.0
            )
            self.images[key] = image
            self.image_times[key] = received_at

    def _feedback_callback(self, message: JointState, spec: Tuple[str, int]) -> None:
        callback_started = time.monotonic()
        key, expected = spec
        position = np.asarray(message.position, dtype=np.float64)
        if position.shape != (expected,):
            rospy.logerr_throttle(
                2.0, "%s feedback must contain exactly %d positions, got %s", key, expected, position.shape
            )
            return
        if not np.isfinite(position).all():
            rospy.logerr_throttle(2.0, "%s feedback contains NaN or infinity", key)
            return
        received_at = time.monotonic()
        with self.lock:
            previous = self.feedback_times.get(key)
            if previous is not None and received_at > previous:
                self.feedback_period_ema_ms[key] = _ema(
                    self.feedback_period_ema_ms.get(key), (received_at - previous) * 1000.0
                )
            self.feedback_callback_ema_ms[key] = _ema(
                self.feedback_callback_ema_ms.get(key), (received_at - callback_started) * 1000.0
            )
            self.feedback[key] = position
            self.feedback_times[key] = received_at

    def _sensor_report_locked(self, now: Optional[float] = None) -> Dict[str, Any]:
        current = time.monotonic() if now is None else now
        missing = [key for key in IMAGE_KEYS if key not in self.images]
        missing.extend(key for key in self.required_feedback_keys if key not in self.feedback)
        image_ages = {
            key: None if key not in self.image_times else max(0.0, current - self.image_times[key]) for key in IMAGE_KEYS
        }
        feedback_ages = {
            key: None if key not in self.feedback_times else max(0.0, current - self.feedback_times[key])
            for key in FEEDBACK_KEYS
        }
        stale = [key for key, age in image_ages.items() if age is not None and age > self.sensor_timeout_sec]
        stale.extend(
            key
            for key in self.required_feedback_keys
            if feedback_ages[key] is not None and feedback_ages[key] > self.sensor_timeout_sec
        )
        image_skew = None
        if len(self.image_times) == len(IMAGE_KEYS):
            image_skew = max(self.image_times.values()) - min(self.image_times.values())
        feedback_skew = None
        if all(key in self.feedback_times for key in self.required_feedback_keys):
            required_times = [self.feedback_times[key] for key in self.required_feedback_keys]
            feedback_skew = max(required_times) - min(required_times)
        skew_ok = (image_skew is None or image_skew <= self.max_image_skew_sec) and (
            feedback_skew is None or feedback_skew <= self.max_feedback_skew_sec
        )
        ready = not missing and not stale and skew_ok
        return {
            "ready": ready,
            "missing": missing,
            "stale": stale,
            "image_ages_sec": image_ages,
            "feedback_ages_sec": feedback_ages,
            "image_skew_sec": image_skew,
            "feedback_skew_sec": feedback_skew,
            "image_rate_hz": {
                key: None
                if self.image_period_ema_ms.get(key, 0.0) <= 0
                else 1000.0 / self.image_period_ema_ms[key]
                for key in IMAGE_KEYS
            },
            "feedback_rate_hz": {
                key: None
                if self.feedback_period_ema_ms.get(key, 0.0) <= 0
                else 1000.0 / self.feedback_period_ema_ms[key]
                for key in FEEDBACK_KEYS
            },
            "image_callback_ms": {key: self.image_callback_ema_ms.get(key) for key in IMAGE_KEYS},
            "feedback_callback_ms": {key: self.feedback_callback_ema_ms.get(key) for key in FEEDBACK_KEYS},
            "eyou_required": self.require_eyou_feedback,
        }

    def _waist_hold_locked(self, now: Optional[float] = None) -> np.ndarray:
        current = time.monotonic() if now is None else now
        age = None if "eyou" not in self.feedback_times else current - self.feedback_times["eyou"]
        if "eyou" in self.feedback and age is not None and age <= self.sensor_timeout_sec:
            return self.feedback["eyou"]
        return self.frozen_waist_position

    def _observation_locked(self) -> Dict[str, Any]:
        report = self._sensor_report_locked()
        if not report["ready"]:
            raise RuntimeError("sensors are not ready: {}".format(report))
        qpos = bpx_mapping.hardware_feedback_to_model_qpos(
            self._waist_hold_locked(), self.feedback["damiao"], self.feedback["feetech"]
        )
        return {
            "qpos": qpos,
            "images": {key: self.images[key] for key in IMAGE_KEYS},
            "prompt": self.prompt,
        }

    def _schedule_inference_locked(self) -> None:
        if (not self.enabled or self.inference_inflight or self.pending_chunk is not None
                or not self.network_connected):
            return
        self.last_scheduled_policy_step = self.policy_step_count
        self.inference_inflight = True
        self.inference_event.set()

    def _maybe_prefetch_locked(self) -> None:
        # Cadence belongs to the policy timeline, not the newly adopted chunk.
        # If inference already consumed >=5 executed steps, request immediately
        # at handoff rather than waiting ANOTHER 5 steps on its trimmed tail.
        if (self.last_scheduled_policy_step is None
                or self.policy_step_count - self.last_scheduled_policy_step >= self.replan_interval_steps):
            self._schedule_inference_locked()

    def _network_loop(self) -> None:
        reconnect_delay = float(self.config["reconnect_interval_sec"])
        while not self.shutdown_event.is_set() and not rospy.is_shutdown():
            if not self.client.connected:
                try:
                    metadata = self.client.connect()
                    with self.lock:
                        self.network_connected = True
                        self.network_error = ""
                    rospy.loginfo("Connected to OpenPI policy server; metadata keys=%s", sorted(metadata))
                except Exception as exc:
                    with self.lock:
                        self.network_connected = False
                        self.network_error = str(exc)
                    rospy.logwarn_throttle(5.0, "Waiting for OpenPI policy server: %s", exc)
                    self.shutdown_event.wait(reconnect_delay)
                    continue

            if not self.inference_event.wait(timeout=0.5):
                continue
            self.inference_event.clear()
            with self.lock:
                if not self.enabled:
                    self.inference_inflight = False
                    continue
                request_generation = self.generation
                request_policy_step = self.policy_step_count
                try:
                    observation = self._observation_locked()
                    observation_created_at = time.monotonic()
                except Exception as exc:
                    self.inference_inflight = False
                    self._suspend_policy_locked("waiting for fresh observation: {}".format(exc))
                    continue
            if not self.enabled:
                continue

            started = time.monotonic()
            with self.lock:
                self.inference_started_at = started
                if self.last_inference_request_started is not None and started > self.last_inference_request_started:
                    self.inference_request_period_ema_ms = _ema(
                        self.inference_request_period_ema_ms,
                        (started - self.last_inference_request_started) * 1000.0,
                    )
                self.last_inference_request_started = started
            phase = "transport_or_server"
            try:
                result = self.client.infer(observation)
                elapsed_ms = (time.monotonic() - started) * 1000.0
                phase = "invalid_action"
                actions = np.asarray(result.get("actions"), dtype=np.float64)
                expected_shape = (self.action_horizon, bpx_mapping.MODEL_DIM)
                if actions.shape != expected_shape:
                    raise ValueError("expected actions {}, got {}".format(expected_shape, actions.shape))
                if not np.isfinite(actions).all():
                    raise ValueError("actions contain NaN or infinity")
                phase = "response_metadata"
                server_timing = result.get("server_timing", {})
                server_ms = server_timing.get("infer_ms") if isinstance(server_timing, dict) else None
                client_timing = _finite_timing(result.get("client_timing", {}))
                server_timing = _finite_timing(server_timing)
                with self.lock:
                    self.inference_started_at = None
                    self.inference_inflight = False
                    if self.enabled and request_generation == self.generation:
                        self.pending_chunk = actions
                        self.pending_observation_step = request_policy_step
                        self.pending_observation_time = observation_created_at
                        self.last_chunk_time = time.monotonic()
                        self.last_inference_ms = elapsed_ms
                        self.last_server_inference_ms = None if server_ms is None else float(server_ms)
                        self.last_client_timing = client_timing
                        self.last_server_timing = server_timing
                        self.timing_samples.append(
                            {
                                "end_to_end_ms": client_timing.get("end_to_end_ms", elapsed_ms),
                                "server_inference_ms": self.last_server_inference_ms,
                                "transport_residual_ms": client_timing.get("transport_residual_ms"),
                            }
                        )
                        self.inference_count += 1
            except Exception as exc:
                self.client.close()
                with self.lock:
                    self.inference_started_at = None
                    self.network_connected = False
                    self.network_error = str(exc)
                    self.last_runtime_error_kind = phase
                    self.last_runtime_error = str(exc)
                    self.last_runtime_error_unix = time.time()
                    if phase == "invalid_action":
                        self.chunk_reject_count += 1
                    self.inference_inflight = False
                    if self.enabled:
                        self._suspend_policy_locked("OpenPI reconnecting after inference error: {}".format(exc))

    def _diagnostics_loop(self) -> None:
        """Bounded 1Hz black box; disk I/O never runs in the control lock/thread."""
        handler = None
        try:
            path = Path(self.diagnostics_file)
            path.parent.mkdir(parents=True, exist_ok=True)
            handler = logging.handlers.RotatingFileHandler(
                str(path), maxBytes=5 * 1024 * 1024, backupCount=2, encoding="utf-8"
            )
            logger = logging.Logger("bpx-diagnostics", level=logging.INFO)
            logger.addHandler(handler)
            rospy.loginfo("HOLD diagnostics saved automatically: %s", path)
            while not self.shutdown_event.is_set() and not rospy.is_shutdown():
                with self.lock:
                    snapshot = self.status_locked()
                    feedback = {key: value.tolist() for key, value in self.feedback.items()}
                    command = None if self.last_command is None else self.last_command.tolist()
                # File writes/rotation/serialization are outside the control lock.
                logger.info(json.dumps({
                    "unix_time": time.time(), "pid": os.getpid(),
                    "diagnostics_version": 1, "build": "20261103-hold-diagnostics",
                    "status": snapshot, "feedback_position": feedback,
                    "last_command": command,
                }, ensure_ascii=False))
                self.shutdown_event.wait(1.0)
        except Exception as exc:
            rospy.logwarn("Automatic diagnostics unavailable (control unchanged): %s", exc)
        finally:
            if handler is not None:
                handler.close()

    def _start_pose_step_locked(self, now: float) -> Tuple[Optional[np.ndarray], str]:
        report = self._sensor_report_locked(now)
        if not report["ready"]:
            return None, "start pose sensor watchdog: missing={}, stale={}, image_skew={}, feedback_skew={}".format(
                report["missing"], report["stale"], report["image_skew_sec"], report["feedback_skew_sec"]
            )
        if self.command_conflicts:
            return None, "start pose blocked by competing publishers: {}".format(", ".join(self.command_conflicts))

        measured = bpx_mapping.hardware_feedback_vector(
            self._waist_hold_locked(now), self.feedback["damiao"], self.feedback["feetech"]
        )
        active = slice(3, bpx_mapping.HARDWARE_DIM)  # Waist is held, never a recovery target.
        target = self.start_pose_target[active]
        actual = measured[active]
        error = np.abs(target - actual)
        worst = int(np.argmax(error))
        self.start_pose_worst_joint = bpx_mapping.COMMAND_NAMES[3 + worst]
        self.start_pose_last_max_error_rad = float(error[worst])
        if self.start_pose_deadline is not None and now >= self.start_pose_deadline:
            return None, "start pose timed out: {} measured {:.4f} rad, target {:.4f} rad, error {:.4f} rad".format(
                self.start_pose_worst_joint, actual[worst], target[worst], error[worst]
            )

        reference = self.start_pose_reference[active]
        step = self.start_pose_max_step[active]
        lead = START_POSE_TRACKING_WINDOW_RAD
        lower = np.maximum(np.maximum(reference - step, actual - lead), bpx_mapping.HARDWARE_LOWER[active])
        upper = np.minimum(np.minimum(reference + step, actual + lead), bpx_mapping.HARDWARE_UPPER[active])
        invalid = np.flatnonzero(lower > upper)
        if invalid.size:
            joint = int(invalid[0])
            return None, "start pose lost tracking: {} measured {:.4f} rad, previous command {:.4f} rad".format(
                bpx_mapping.COMMAND_NAMES[3 + joint], actual[joint], reference[joint]
            )

        initial = np.maximum(self.start_pose_initial_delta[active], self.start_pose_tolerance)
        self.start_pose_progress = float(np.clip(1.0 - np.max(error / initial), 0.0, 0.999))
        if (self.start_pose_publish_count and np.array_equal(reference, target)
                and np.all(error <= self.start_pose_tolerance)):
            self.start_pose_phase = "settling"
            feedback_times = (self.feedback_times["damiao"], self.feedback_times["feetech"])
            previous_times = self.start_pose_settle_feedback_times
            if previous_times is None:
                self.start_pose_settle_feedback_times = feedback_times
                self.start_pose_settle_started_at = now
            elif all(current > previous for current, previous in zip(feedback_times, previous_times)):
                self.start_pose_settle_feedback_times = feedback_times
                if now - self.start_pose_settle_started_at >= START_POSE_SETTLE_SEC:
                    self.start_pose_active = False
                    self.start_pose_phase = "reached"
                    self.start_pose_progress = 1.0
                    self.start_pose_started_at = self.start_pose_deadline = None
                    rospy.loginfo("Task start pose verified with fresh feedback; start-pose controller stopped")
                    return None, ""
        else:
            self.start_pose_phase = "moving"
            self.start_pose_settle_started_at = None
            self.start_pose_settle_feedback_times = None

        command = measured.copy()
        command[active] = np.clip(target, lower, upper)
        return command, ""

    def _control_loop(self) -> None:
        rate = rospy.Rate(self.control_rate_hz)
        while not rospy.is_shutdown() and not self.shutdown_event.is_set():
            control_tick = time.monotonic()
            command = None
            command_generation = None
            command_owner = None
            fault_message = ""
            should_hold = False
            with self.lock:
                if self.last_control_tick is not None and control_tick > self.last_control_tick:
                    self.control_period_ema_ms = _ema(
                        self.control_period_ema_ms, (control_tick - self.last_control_tick) * 1000.0
                    )
                self.last_control_tick = control_tick
                if self.start_pose_active:
                    command, fault_message = self._start_pose_step_locked(time.monotonic())
                    command_generation = self.generation
                    command_owner = "start_pose"
                elif self.enabled:
                    report = self._sensor_report_locked()
                    if not report["ready"]:
                        skewed = []
                        if (
                            report["image_skew_sec"] is not None
                            and report["image_skew_sec"] > self.max_image_skew_sec
                        ):
                            skewed.append("images")
                        if (
                            report["feedback_skew_sec"] is not None
                            and report["feedback_skew_sec"] > self.max_feedback_skew_sec
                        ):
                            skewed.append("feedback")
                        reason = "waiting for sensors (missing={}, stale={}, skewed={})".format(
                            report["missing"], report["stale"], skewed
                        )
                        self._suspend_policy_locked(reason)
                        if all(key in self.feedback for key in self.required_feedback_keys):
                            command = bpx_mapping.hardware_feedback_vector(
                                self._waist_hold_locked(), self.feedback["damiao"], self.feedback["feetech"]
                            )
                            command = np.clip(command, bpx_mapping.HARDWARE_LOWER, bpx_mapping.HARDWARE_UPPER)
                            command_generation = self.generation
                            command_owner = "policy"
                    else:
                        if self.pending_chunk is not None:
                            handoff_time = time.monotonic()
                            observation_step = (
                                self.policy_step_count
                                if self.pending_observation_step is None
                                else self.pending_observation_step
                            )
                            delay_steps = max(0, self.policy_step_count - observation_step)
                            new_index = min(delay_steps, self.pending_chunk.shape[0] - 1)
                            if self.active_chunk is not None and self.active_index < self.active_chunk.shape[0]:
                                self.active_chunk = bpx_mapping.blend_action_chunk_handoff(
                                    self.active_chunk,
                                    self.active_index,
                                    self.pending_chunk,
                                    new_index,
                                    self.handoff_blend_steps,
                                )
                            else:
                                self.active_chunk = self.pending_chunk[new_index:].copy()
                            self.pending_chunk = None
                            self.pending_observation_step = None
                            if self.pending_observation_time is not None:
                                self.last_observation_to_action_ms = (
                                    handoff_time - self.pending_observation_time
                                ) * 1000.0
                            self.pending_observation_time = None
                            self.active_index = 0
                            self.inference_gap_started = None
                            self.last_handoff_delay_steps = new_index
                            self.handoff_count += 1
                            self.transient_hold_reason = ""
                            self._maybe_prefetch_locked()
                        if self.active_chunk is not None:
                            if self.active_index >= self.active_chunk.shape[0]:
                                self._schedule_inference_locked()
                                now = time.monotonic()
                                if self.inference_gap_started is None:
                                    self.inference_gap_started = now
                                    self.inference_gap_hold_count += 1
                                    self.last_safety_intervention = "inference gap: holding measured position"
                                    rospy.logwarn(
                                        "Action chunk exhausted; holding measured position while awaiting inference"
                                    )
                                gap_sec = now - self.inference_gap_started
                                self.max_inference_gap_ms = max(self.max_inference_gap_ms, gap_sec * 1000.0)
                                self.transient_hold_reason = "waiting for the next action chunk; holding measured pose"
                                command = bpx_mapping.hardware_feedback_vector(
                                    self._waist_hold_locked(), self.feedback["damiao"], self.feedback["feetech"]
                                )
                                command = np.clip(command, bpx_mapping.HARDWARE_LOWER, bpx_mapping.HARDWARE_UPPER)
                                command_generation = self.generation
                                command_owner = "policy"
                                self.last_command = command
                            else:
                                raw_action = self.active_chunk[self.active_index]
                                self.active_index += 1
                                self.policy_step_count += 1
                                raw_target = bpx_mapping.model_action_to_hardware_target(
                                    raw_action, self._waist_hold_locked()
                                )
                                target = np.clip(raw_target, bpx_mapping.HARDWARE_LOWER, bpx_mapping.HARDWARE_UPPER)
                                hard_clip_mask = ~np.isclose(raw_target, target, rtol=0.0, atol=1e-12)
                                command = target
                                if hard_clip_mask.any():
                                    self.hard_limit_clip_by_motor += hard_clip_mask.astype(np.int64)
                                    self.last_safety_intervention = "physical position limit"
                                command_generation = self.generation
                                command_owner = "policy"
                                self.last_command = command
                                self._maybe_prefetch_locked()
                        else:
                            self._schedule_inference_locked()
                            self.transient_hold_reason = (
                                "waiting for the first action chunk"
                                if self.network_connected
                                else "waiting for the policy server to reconnect"
                            )
                            command = bpx_mapping.hardware_feedback_vector(
                                self._waist_hold_locked(), self.feedback["damiao"], self.feedback["feetech"]
                            )
                            command = np.clip(command, bpx_mapping.HARDWARE_LOWER, bpx_mapping.HARDWARE_UPPER)
                            command_generation = self.generation
                            command_owner = "policy"

                if self.enabled and self.transient_hold_reason:
                    request_age = (
                        None if self.inference_started_at is None
                        else round((time.monotonic() - self.inference_started_at) * 1000.0, 1)
                    )
                    rospy.logwarn_throttle(
                        5.0, "POLICY HOLD reason=%s; request_age_ms=%s; last_e2e_ms=%s; network_error=%s",
                        self.transient_hold_reason, request_age, self.last_inference_ms, self.network_error,
                    )
                if fault_message:
                    should_hold = self._disable_locked(fault_message, fault=True)

            if should_hold:
                self._publish_hold_once()
            if command is not None:
                try:
                    with self.lock:
                        owner_active = (
                            (command_owner == "policy" and self.enabled)
                            or (command_owner == "start_pose" and self.start_pose_active)
                        )
                        if not owner_active or command_generation != self.generation:
                            command = None
                        elif self.publish_commands:
                            self._publish_command(command)
                        elif command_owner == "policy" and self.publish_count % 30 == 0:
                            rospy.loginfo("DRY-RUN action[0:5]=%s", np.array2string(command[:5], precision=4))
                        if command is not None:
                            if command_owner == "policy":
                                self.publish_count += 1
                            else:
                                self.start_pose_reference = command
                                self.start_pose_publish_count += 1
                except Exception as exc:
                    with self.lock:
                        should_hold = self._disable_locked(
                            "hardware command publish failed: {}".format(exc), fault=True
                        )
                    if should_hold:
                        self._publish_hold_once()
            try:
                rate.sleep()
            except rospy.ROSInterruptException:
                break

    def _publish_command(self, command: np.ndarray) -> None:
        values = np.asarray(command, dtype=np.float64)
        if values.shape != (bpx_mapping.HARDWARE_DIM,) or not np.isfinite(values).all():
            raise ValueError("refusing invalid hardware command")
        message = JointState()
        message.header.stamp = rospy.Time.now()
        message.name = list(bpx_mapping.COMMAND_NAMES)
        message.position = values.tolist()
        message.velocity = []
        message.effort = []
        publish_started = time.monotonic()
        self.command_publisher.publish(message)
        published_at = time.monotonic()
        self.last_publish_call_ms = (published_at - publish_started) * 1000.0
        if self.last_command_publish_time is not None and published_at > self.last_command_publish_time:
            self.command_publish_period_ema_ms = _ema(
                self.command_publish_period_ema_ms,
                (published_at - self.last_command_publish_time) * 1000.0,
            )
        self.last_command_publish_time = published_at

    def _query_command_conflicts(self) -> list[str]:
        """Return other ROS nodes currently publishing the hardware command topic."""
        resolved_topic = rospy.resolve_name(self.topics["command"])
        own_node = rospy.get_name()
        publishers, _, _ = rosgraph.Master(own_node).getSystemState()
        for topic, nodes in publishers:
            if topic == resolved_topic:
                return sorted(node for node in set(nodes) if node != own_node)
        return []

    def _publisher_watchdog_loop(self) -> None:
        while not self.shutdown_event.wait(0.5) and not rospy.is_shutdown():
            try:
                conflicts = self._query_command_conflicts()
                check_error = ""
            except Exception as exc:
                conflicts = []
                check_error = str(exc)
            publish_hold = False
            with self.lock:
                self.command_conflicts = conflicts
                self.publisher_check_error = check_error
                if check_error:
                    rospy.logwarn_throttle(5.0, "ROS publisher watchdog query failed; retrying: %s", check_error)
                if (self.enabled or self.start_pose_active) and conflicts:
                    reason = "competing /command_joint_states publisher(s): {}".format(", ".join(conflicts))
                    self._disable_locked(reason, fault=True)
            if publish_hold:
                self._publish_hold_once()

    def _publish_hold_once(self) -> None:
        if not self.publish_commands:
            return
        with self.lock:
            if self.enabled or self.start_pose_active:
                return  # A newer authorized motion owns the publisher now.
            if any(key not in self.feedback for key in self.required_feedback_keys):
                return
            hold = bpx_mapping.hardware_feedback_vector(
                self._waist_hold_locked(), self.feedback["damiao"], self.feedback["feetech"]
            )
            hold = np.clip(hold, bpx_mapping.HARDWARE_LOWER, bpx_mapping.HARDWARE_UPPER)
            self._publish_command(hold)

    def _suspend_policy_locked(self, reason: str) -> None:
        """Pause commands for a recoverable condition without revoking enable."""
        if not self.enabled or self.transient_hold_reason == reason:
            return
        self.generation += 1
        self.inference_inflight = False
        self.pending_chunk = None
        self.pending_observation_step = None
        self.pending_observation_time = None
        self.active_chunk = None
        self.active_index = 0
        self.inference_gap_started = None
        self.transient_hold_reason = reason
        self.transient_hold_count += 1
        rospy.logwarn("Policy temporarily holding measured pose; automatic recovery enabled: %s", reason)

    def _disable_locked(self, reason: str, fault: bool) -> bool:
        was_enabled = self.enabled or self.start_pose_active
        if self.start_pose_active:
            self.start_pose_phase = "fault" if fault else "cancelled"
        self.enabled = False
        self.start_pose_active = False
        self.start_pose_started_at = None
        self.start_pose_deadline = None
        self.start_pose_reference = None
        self.start_pose_settle_started_at = None
        self.start_pose_settle_feedback_times = None
        self.generation += 1
        self.inference_inflight = False
        self.pending_chunk = None
        self.pending_observation_step = None
        self.pending_observation_time = None
        self.active_chunk = None
        self.active_index = 0
        self.inference_gap_started = None
        self.transient_hold_reason = ""
        self.last_command = None
        if fault:
            self.fault = reason
            rospy.logerr("Policy control automatically disabled: %s", reason)
        elif reason:
            rospy.logwarn("Policy control disabled: %s", reason)
        return was_enabled

    def set_start_pose(self) -> Dict[str, Any]:
        try:
            conflicts = self._query_command_conflicts()
            publisher_check_error = ""
        except Exception as exc:
            conflicts = []
            publisher_check_error = str(exc)
        with self.lock:
            self.command_conflicts = conflicts
            self.publisher_check_error = publisher_check_error
            if self.start_pose_active:
                return {"ok": True, "message": "start-pose motion is already active", "status": self.status_locked()}
            if not self.publish_commands:
                return {"ok": False, "error": "start-pose motion requires publish_commands=true"}
            report = self._sensor_report_locked()
            if not report["ready"]:
                return {"ok": False, "error": "sensor gate rejected start-pose motion: {}".format(report)}
            if self.publisher_check_error:
                return {"ok": False, "error": "ROS publisher safety check failed: {}".format(self.publisher_check_error)}
            if self.command_conflicts:
                return {
                    "ok": False,
                    "error": "stop competing /command_joint_states publisher(s): {}".format(
                        ", ".join(self.command_conflicts)
                    ),
                }
            measured = bpx_mapping.hardware_feedback_vector(
                self._waist_hold_locked(), self.feedback["damiao"], self.feedback["feetech"]
            )
            # A confirmed return request is an explicit STOP-policy-then-return
            # transaction, including from HOLD (which deliberately keeps enabled).
            # Validate all gates first; never leave old inference authorized.
            self._disable_locked("operator requested task start pose", fault=False)
            self.inference_event.clear()
            target = self.start_pose_target.copy()
            target[:3] = measured[:3]
            active_slice = slice(3, bpx_mapping.HARDWARE_DIM)
            initial_delta = np.abs(target - measured)
            estimated_sec = float(
                np.max(
                    initial_delta[active_slice]
                    / np.asarray(self.start_pose_config["max_velocity_rad_s"], dtype=np.float64)[active_slice]
                )
            )
            now = time.monotonic()
            self.generation += 1
            self.fault = ""
            self.start_pose_active = True
            self.start_pose_phase = "moving"
            self.start_pose_reference = np.clip(measured, bpx_mapping.HARDWARE_LOWER, bpx_mapping.HARDWARE_UPPER)
            self.start_pose_started_at = now
            self.start_pose_deadline = now + (
                estimated_sec * float(self.start_pose_config["timeout_scale"])
                + float(self.start_pose_config["timeout_margin_sec"])
            )
            self.start_pose_initial_delta = initial_delta
            self.start_pose_progress = 0.0
            self.start_pose_publish_count = 0
            self.start_pose_last_max_error_rad = float(initial_delta[active_slice].max())
            self.start_pose_worst_joint = bpx_mapping.COMMAND_NAMES[3 + int(np.argmax(initial_delta[active_slice]))]
            rospy.logwarn(
                "START-POSE MOTION ENABLED by explicit local request; source=%s estimated=%.2fs",
                self.start_pose_config.get("source", "unknown"),
                estimated_sec,
            )
            return {"ok": True, "message": "start-pose motion enabled", "status": self.status_locked()}

    def set_enabled(self, requested: bool) -> Dict[str, Any]:
        publish_hold = False
        if requested:
            try:
                conflicts = self._query_command_conflicts()
                publisher_check_error = ""
            except Exception as exc:
                conflicts = []
                publisher_check_error = str(exc)
            with self.lock:
                self.command_conflicts = conflicts
                self.publisher_check_error = publisher_check_error
        with self.lock:
            if requested:
                if self.enabled:
                    return {"ok": True, "message": "policy control is already enabled", "status": self.status_locked()}
                if self.start_pose_active:
                    return {"ok": False, "error": "stop start-pose motion before enabling policy control"}
                report = self._sensor_report_locked()
                if not report["ready"]:
                    return {"ok": False, "error": "sensor gate rejected enable: {}".format(report)}
                if not self.network_connected or not self.client.connected:
                    return {"ok": False, "error": "OpenPI policy server is not connected"}
                if self.publisher_check_error:
                    return {"ok": False, "error": "ROS publisher safety check failed: {}".format(self.publisher_check_error)}
                if self.command_conflicts:
                    return {
                        "ok": False,
                        "error": "stop competing /command_joint_states publisher(s): {}".format(
                            ", ".join(self.command_conflicts)
                        ),
                    }
                self.enabled = True
                self.last_runtime_error_kind = ""
                self.last_runtime_error = ""
                self.last_runtime_error_unix = None
                self.generation += 1
                self.fault = ""
                self.pending_chunk = None
                self.pending_observation_step = None
                self.pending_observation_time = None
                self.active_chunk = None
                self.active_index = 0
                self.policy_step_count = 0
                self.last_scheduled_policy_step = None
                self.inference_gap_started = None
                self.last_handoff_delay_steps = None
                self.handoff_count = 0
                self.last_observation_to_action_ms = None
                self.last_inference_request_started = None
                self.inference_request_period_ema_ms = None
                self.timing_samples.clear()
                self.transient_hold_reason = "waiting for the first action chunk"
                self.transient_hold_count = 0
                self.last_command = bpx_mapping.hardware_feedback_vector(
                    self._waist_hold_locked(), self.feedback["damiao"], self.feedback["feetech"]
                )
                self.hard_limit_clip_by_motor.fill(0)
                self.chunk_reject_count = 0
                self.inference_gap_hold_count = 0
                self.max_inference_gap_ms = 0.0
                self.last_safety_intervention = ""
                self._schedule_inference_locked()
                rospy.logwarn("POLICY CONTROL ENABLED by explicit local control request")
                return {"ok": True, "message": "policy inference and control enabled", "status": self.status_locked()}
            publish_hold = self._disable_locked("operator request", fault=False)
            result = {"ok": True, "message": "policy control disabled", "status": self.status_locked()}
        if publish_hold:
            self._publish_hold_once()
        return result

    def set_prompt(self, requested_prompt: Any) -> Dict[str, Any]:
        prompt = normalize_prompt(requested_prompt)
        with self.lock:
            if self.enabled:
                return {"ok": False, "error": "disable policy control before changing the prompt"}
            if self.start_pose_active:
                return {"ok": False, "error": "stop start-pose motion before changing the prompt"}
            self.prompt = prompt
            rospy.loginfo("POLICY PROMPT SET: %s", prompt)
            return {"ok": True, "message": "policy prompt updated", "status": self.status_locked()}

    def status_locked(self) -> Dict[str, Any]:
        report = self._sensor_report_locked()
        now = time.monotonic()

        def percentile(name: str, quantile: float) -> Optional[float]:
            samples = [sample.get(name) for sample in self.timing_samples]
            finite = [float(value) for value in samples if value is not None and np.isfinite(value)]
            return None if not finite else float(np.percentile(finite, quantile))

        client_timing = self.last_client_timing
        server_timing = self.last_server_timing
        timing = {
            "end_to_end_ms": client_timing.get("end_to_end_ms", self.last_inference_ms),
            "inflight_age_ms": (
                None if self.inference_started_at is None
                else max(0.0, (now - self.inference_started_at) * 1000.0)
            ),
            "server_inference_ms": server_timing.get("infer_ms", self.last_server_inference_ms),
            "server_request_unpack_ms": server_timing.get("request_unpack_ms"),
            "server_pre_response_ms": server_timing.get("pre_response_ms"),
            "request_pack_ms": client_timing.get("request_pack_ms"),
            "request_compression_ms": client_timing.get("request_compression_ms"),
            "request_uncompressed_bytes": client_timing.get("request_uncompressed_bytes"),
            "socket_send_ms": client_timing.get("socket_send_ms"),
            "response_wait_ms": client_timing.get("response_wait_ms"),
            "response_unpack_ms": client_timing.get("response_unpack_ms"),
            "wire_round_trip_ms": client_timing.get("wire_round_trip_ms"),
            "transport_residual_ms": client_timing.get("transport_residual_ms"),
            "uplink_estimate_ms": client_timing.get("uplink_estimate_ms"),
            "downlink_estimate_ms": client_timing.get("downlink_estimate_ms"),
            "request_bytes": client_timing.get("request_bytes"),
            "response_bytes": client_timing.get("response_bytes"),
            "request_rate_hz": (
                None
                if self.inference_request_period_ema_ms is None or self.inference_request_period_ema_ms <= 0
                else 1000.0 / self.inference_request_period_ema_ms
            ),
            "target_request_rate_hz": self.control_rate_hz / self.replan_interval_steps,
            "control_loop_hz": (
                None
                if self.control_period_ema_ms is None or self.control_period_ema_ms <= 0
                else 1000.0 / self.control_period_ema_ms
            ),
            "command_publish_hz": (
                None
                if self.command_publish_period_ema_ms is None or self.command_publish_period_ema_ms <= 0
                else 1000.0 / self.command_publish_period_ema_ms
            ),
            "publish_call_ms": self.last_publish_call_ms,
            "command_age_ms": (
                None
                if self.last_command_publish_time is None
                else max(0.0, (now - self.last_command_publish_time) * 1000.0)
            ),
            "observation_to_action_ms": self.last_observation_to_action_ms,
            "handoff_delay_steps": self.last_handoff_delay_steps,
            "active_chunk_remaining_steps": (
                0 if self.active_chunk is None else max(0, int(self.active_chunk.shape[0] - self.active_index))
            ),
            "sample_count": len(self.timing_samples),
            "end_to_end_p50_ms": percentile("end_to_end_ms", 50),
            "end_to_end_p95_ms": percentile("end_to_end_ms", 95),
            "server_inference_p50_ms": percentile("server_inference_ms", 50),
            "server_inference_p95_ms": percentile("server_inference_ms", 95),
            "transport_p50_ms": percentile("transport_residual_ms", 50),
            "transport_p95_ms": percentile("transport_residual_ms", 95),
            "one_way_latency_is_estimated": True,
        }
        if self.start_pose_active:
            mode = "start_pose"
        elif self.enabled and self.transient_hold_reason:
            mode = "holding"
        elif self.enabled:
            mode = "enabled" if self.publish_commands else "dry_run"
        elif self.fault:
            mode = "fault"
        elif report["ready"] and self.network_connected:
            mode = "ready"
        else:
            mode = "waiting"
        return {
            "mode": mode,
            "enabled": self.enabled,
            "publishing": (self.enabled or self.start_pose_active) and self.publish_commands,
            "dry_run": not self.publish_commands,
            "prompt": self.prompt,
            "can_set_prompt": (not self.enabled) and (not self.start_pose_active),
            "can_enable": (
                (not self.enabled)
                and (not self.start_pose_active)
                and report["ready"]
                and self.network_connected
                and not self.command_conflicts
                and not self.publisher_check_error
            ),
            "can_start_pose": (
                (not self.start_pose_active)
                and self.publish_commands
                and report["ready"]
                and not self.command_conflicts
                and not self.publisher_check_error
            ),
            "start_pose_active": self.start_pose_active,
            "start_pose_source": self.start_pose_config.get("source", ""),
            "start_pose_progress": self.start_pose_progress,
            "start_pose_publish_count": self.start_pose_publish_count,
            "start_pose_last_max_error_rad": self.start_pose_last_max_error_rad,
            "start_pose_phase": self.start_pose_phase,
            "start_pose_worst_joint": self.start_pose_worst_joint,
            "network_connected": self.network_connected,
            "network_error": self.network_error,
            "command_conflicts": list(self.command_conflicts),
            "publisher_check_error": self.publisher_check_error,
            "server": "{}:{}".format(self.config["server_host"], self.config["server_port"]),
            "fault": self.fault,
            "sensors": report,
            "inference_inflight": self.inference_inflight,
            "last_runtime_error_kind": self.last_runtime_error_kind,
            "last_runtime_error": self.last_runtime_error,
            "last_runtime_error_unix": self.last_runtime_error_unix,
            "diagnostics_file": self.diagnostics_file,
            "request_compression_negotiated": self.client.metadata.get("request_compression") == "zlib-v1",
            "active_action_index": self.active_index,
            "inference_count": self.inference_count,
            "publish_count": self.publish_count,
            "hard_limit_clip_count": int(self.hard_limit_clip_by_motor.sum()),
            "chunk_reject_count": self.chunk_reject_count,
            "inference_gap_hold_count": self.inference_gap_hold_count,
            "max_inference_gap_ms": self.max_inference_gap_ms,
            "transient_hold_reason": self.transient_hold_reason,
            "transient_hold_count": self.transient_hold_count,
            "last_handoff_delay_steps": self.last_handoff_delay_steps,
            "handoff_blend_steps": self.handoff_blend_steps,
            "handoff_count": self.handoff_count,
            "hard_limit_clip_by_motor": self.hard_limit_clip_by_motor.tolist(),
            "last_safety_intervention": self.last_safety_intervention,
            "last_inference_ms": self.last_inference_ms,
            "last_server_inference_ms": self.last_server_inference_ms,
            "control_rate_hz": self.control_rate_hz,
            "timing": timing,
        }

    def status(self) -> Dict[str, Any]:
        with self.lock:
            return self.status_locked()

    def _control_socket_loop(self) -> None:
        path = Path(self.control_socket_path)
        try:
            path.unlink()
        except FileNotFoundError:
            pass
        server = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self.control_socket = server
        server.bind(str(path))
        os.chmod(str(path), 0o600)
        server.listen(4)
        server.settimeout(0.5)
        while not self.shutdown_event.is_set() and not rospy.is_shutdown():
            try:
                connection, _ = server.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            with connection:
                connection.settimeout(1.0)
                try:
                    payload = b""
                    while b"\n" not in payload and len(payload) <= 4096:
                        block = connection.recv(4096)
                        if not block:
                            break
                        payload += block
                    request = json.loads(payload.split(b"\n", 1)[0].decode("utf-8"))
                    command = request.get("command")
                    if command == "status":
                        response = {"ok": True, "status": self.status()}
                    elif command == "enable":
                        response = self.set_enabled(True)
                    elif command == "disable":
                        response = self.set_enabled(False)
                    elif command == "start_pose":
                        response = self.set_start_pose()
                    elif command == "set_prompt":
                        response = self.set_prompt(request.get("prompt"))
                    else:
                        response = {"ok": False, "error": "unknown control command"}
                except Exception as exc:
                    response = {"ok": False, "error": str(exc)}
                connection.sendall((json.dumps(response, ensure_ascii=False) + "\n").encode("utf-8"))
        try:
            server.close()
        finally:
            try:
                path.unlink()
            except FileNotFoundError:
                pass

    def shutdown(self) -> None:
        if self.shutdown_event.is_set():
            return
        rospy.logwarn("Shutting down OpenPI bridge; policy control is being disabled")
        self.set_enabled(False)
        self.shutdown_event.set()
        self.inference_event.set()
        self.client.close()
        if self.control_socket is not None:
            try:
                self.control_socket.close()
            except OSError:
                pass
