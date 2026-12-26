from importlib import import_module
from inspect import signature

from .base import RobotHardware


def load_real_robot(config):
    entry = config.get("adapter")
    if not entry:
        raise ValueError("real 模式需要已验证的硬件适配器 hardware.adapter")
    module, name = entry.split(":", 1)
    robot = getattr(import_module(module), name)(config.get("options", {}))
    if not isinstance(robot, RobotHardware):
        raise TypeError("真实硬件适配器必须实现 RobotHardware")
    try:
        signature(robot.feedback).bind(images=True, arm="left")
        signature(robot.apply_action).bind((), arm="left")
        signature(robot.release_to_operator).bind(arm="left")
    except (TypeError, ValueError) as exc:
        raise TypeError("真实硬件适配器须实现支持 arm 参数的状态、动作和交付接口") from exc
    return robot
