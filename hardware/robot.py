from importlib import import_module

from .base import RobotHardware


def load_real_robot(config):
    entry = config.get("adapter")
    if not entry:
        raise ValueError("real 模式需要已验证的硬件适配器 hardware.adapter")
    module, name = entry.split(":", 1)
    robot = getattr(import_module(module), name)(config.get("options", {}))
    if not isinstance(robot, RobotHardware):
        raise TypeError("真实硬件适配器必须实现 RobotHardware")
    return robot
