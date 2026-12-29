"""Pure BPX model/raw-joint to physical-hardware mapping helpers.

This module deliberately has no ROS dependency so the safety-critical mapping
can be tested on a development machine.  OpenPI exposes the trained BPX policy
as raw 23-D joint vectors; the physical robot driver consumes exactly 21
positions in the fixed motor order declared below.
"""

from __future__ import annotations

from typing import Sequence, Tuple

import numpy as np


MODEL_DIM = 23
HARDWARE_DIM = 21
GRIPPER_MAX_ANGLE = 0.8923
GRIPPER_MAX_WIDTH_M = 0.08
GRIPPER_HALF_TRAVEL_M = 0.04

COMMAND_NAMES = (
    "eyou_motor1",
    "eyou_motor2",
    "eyou_motor3",
    "damiao_motor1",
    "damiao_motor2",
    "damiao_motor3",
    "damiao_motor4",
    "damiao_motor5",
    "damiao_motor6",
    "damiao_motor7",
    "damiao_motor8",
    "feetech_motor1",
    "feetech_motor2",
    "feetech_motor3",
    "feetech_motor4",
    "feetech_motor5",
    "feetech_motor6",
    "feetech_motor7",
    "feetech_motor8",
    "feetech_motor9",
    "feetech_motor10",
)

# Authoritative physical limits supplied with the 21-motor table.  They apply
# to /command_joint_states, not to the internal 23-D model representation.
HARDWARE_LOWER = np.asarray(
    [
        -0.1,
        -0.1,
        -0.1,
        -1.57,
        -0.8,
        -1.57,
        -1.57,
        -1.57,
        -1.1,
        -1.57,
        -0.2,
        -1.57,
        -1.2,
        -1.57,
        -0.8,
        -0.8,
        -1.57,
        -0.8,
        -0.8,
        -0.8923,
        -0.8923,
    ],
    dtype=np.float64,
)
HARDWARE_UPPER = np.asarray(
    [
        0.1,
        0.1,
        0.1,
        1.2,
        1.1,
        1.57,
        0.2,
        1.2,
        0.8,
        1.57,
        1.57,
        1.57,
        1.0,
        1.57,
        0.8,
        0.8,
        1.57,
        0.8,
        0.8,
        0.8923,
        0.8923,
    ],
    dtype=np.float64,
)


def _vector(values: Sequence[float], size: int, label: str) -> np.ndarray:
    result = np.asarray(values, dtype=np.float64)
    if result.shape != (size,):
        raise ValueError("{} must have shape ({},), got {}".format(label, size, result.shape))
    if not np.isfinite(result).all():
        raise ValueError("{} contains NaN or infinity".format(label))
    return result


def gripper_angle_to_model_pair(angle: float) -> Tuple[float, float]:
    """Reuse the existing hardware-feedback -> simulated-jaw formula."""
    value = float(angle)
    if not np.isfinite(value):
        raise ValueError("gripper angle must be finite")
    width = (value / GRIPPER_MAX_ANGLE) * GRIPPER_MAX_WIDTH_M
    linear_position = GRIPPER_HALF_TRAVEL_M - width / 2.0
    return linear_position, linear_position


def model_pair_to_gripper_angle(first: float, second: float) -> float:
    """Reuse the existing simulated-jaw -> physical-gripper formula."""
    pair = _vector((first, second), 2, "gripper pair")
    linear_position = float(pair.mean())
    width = (GRIPPER_HALF_TRAVEL_M - linear_position) * 2.0
    width = float(np.clip(width, 0.0, GRIPPER_MAX_WIDTH_M))
    return (width / GRIPPER_MAX_WIDTH_M) * GRIPPER_MAX_ANGLE


def hardware_feedback_to_model_qpos(
    eyou_position: Sequence[float],
    damiao_position: Sequence[float],
    feetech_position: Sequence[float],
) -> np.ndarray:
    """Convert the three physical feedback arrays into trained raw-23 order."""
    eyou = _vector(eyou_position, 3, "eyou feedback")
    damiao = _vector(damiao_position, 8, "damiao feedback")
    feetech = _vector(feetech_position, 10, "feetech feedback")

    qpos = np.zeros(MODEL_DIM, dtype=np.float32)
    qpos[0:3] = eyou
    qpos[3:7] = damiao[0:4]
    qpos[7:10] = feetech[2:5]
    qpos[10:12] = gripper_angle_to_model_pair(feetech[8])
    qpos[12:16] = damiao[4:8]
    qpos[16:19] = feetech[5:8]
    qpos[19:21] = gripper_angle_to_model_pair(feetech[9])
    qpos[21:23] = feetech[0:2]
    return qpos


def hardware_feedback_vector(
    eyou_position: Sequence[float],
    damiao_position: Sequence[float],
    feetech_position: Sequence[float],
) -> np.ndarray:
    """Return feedback in /command_joint_states 21-motor order."""
    return np.concatenate(
        [
            _vector(eyou_position, 3, "eyou feedback"),
            _vector(damiao_position, 8, "damiao feedback"),
            _vector(feetech_position, 10, "feetech feedback"),
        ]
    )


def bounded_target_step(
    measured: Sequence[float],
    target: Sequence[float],
    max_step: Sequence[float],
) -> np.ndarray:
    """Move from measured feedback toward target without exceeding max_step."""
    measured_vector = _vector(measured, HARDWARE_DIM, "hardware feedback")
    target_vector = _vector(target, HARDWARE_DIM, "hardware target")
    limits = _vector(max_step, HARDWARE_DIM, "target step limits")
    if np.any(limits <= 0):
        raise ValueError("target step limits must be positive")
    return measured_vector + np.clip(target_vector - measured_vector, -limits, limits)


def blend_action_chunk_handoff(
    current_chunk: np.ndarray,
    current_index: int,
    new_chunk: np.ndarray,
    new_index: int,
    blend_steps: int,
) -> np.ndarray:
    """Align an asynchronous prediction and blend only its overlapping prefix.

    ``new_index`` is the number of 30 Hz policy steps that elapsed while the
    new chunk was being inferred.  Skipping that prefix prevents commands for
    already elapsed timesteps from being replayed.  The short overlap blend
    removes the position discontinuity at handoff without filtering the rest
    of the model prediction.
    """
    current = np.asarray(current_chunk, dtype=np.float64)
    new = np.asarray(new_chunk, dtype=np.float64)
    if current.ndim != 2 or new.ndim != 2 or current.shape[1:] != (MODEL_DIM,) or new.shape[1:] != (MODEL_DIM,):
        raise ValueError("action chunks must have shape (steps, {})".format(MODEL_DIM))
    if not np.isfinite(current).all() or not np.isfinite(new).all():
        raise ValueError("action chunks contain NaN or infinity")
    if not 0 <= int(current_index) <= current.shape[0]:
        raise ValueError("current_index is outside the current chunk")
    if not 0 <= int(new_index) < new.shape[0]:
        raise ValueError("new_index is outside the new chunk")
    if int(blend_steps) < 0:
        raise ValueError("blend_steps must be non-negative")

    result = new[int(new_index) :].copy()
    current_tail = current[int(current_index) :]
    overlap = min(int(blend_steps), current_tail.shape[0], result.shape[0])
    if overlap:
        weights = np.linspace(1.0 / overlap, 1.0, overlap, dtype=np.float64)[:, None]
        result[:overlap] = (1.0 - weights) * current_tail[:overlap] + weights * result[:overlap]
    return result


def model_action_to_hardware_command(
    action: Sequence[float],
    waist_hold_position: Sequence[float],
) -> np.ndarray:
    """Convert one absolute raw-23 model action to the 21-motor command order.

    The policy's waist output is intentionally ignored.  The three waist
    commands are replaced by the latest measured waist positions so enabling
    the policy cannot command an unexpected return to zero.
    """
    command = model_action_to_hardware_target(action, waist_hold_position)
    return np.clip(command, HARDWARE_LOWER, HARDWARE_UPPER)


def model_action_to_hardware_target(
    action: Sequence[float],
    waist_hold_position: Sequence[float],
) -> np.ndarray:
    """Convert raw-23 action to 21 motors without applying hard limits.

    This split lets the runtime report whenever a physical hard limit actually
    intervenes instead of silently hiding it inside the mapping function.
    """
    raw = _vector(action, MODEL_DIM, "model action")
    waist = _vector(waist_hold_position, 3, "waist hold position")
    command = np.zeros(HARDWARE_DIM, dtype=np.float64)
    command[0:3] = waist
    command[3:7] = raw[3:7]
    command[7:11] = raw[12:16]
    command[11:13] = raw[21:23]
    command[13:16] = raw[7:10]
    command[16:19] = raw[16:19]
    command[19] = model_pair_to_gripper_angle(raw[10], raw[11])
    command[20] = model_pair_to_gripper_angle(raw[19], raw[20])
    return command
