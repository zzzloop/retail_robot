from .base import Feedback, RobotHardware
from vla.client import ARMS


class MockRobot(RobotHardware):
    def __init__(self, config):
        self.config = config
        self.actions = 0
        self.owner = None
        self.active_arm = None
        self.held_item = False

    async def ready(self):
        return self.owner is None and not self.held_item

    async def feedback(self, *, images=False, arm=None):
        holding = self.held_item and arm in (None, self.active_arm)
        return Feedback(
            base_stopped=self.owner is None,
            model_state=[0.0] * self.config["state_dim"],
            joint_positions=(0.0, 0.0),
            joint_velocities=(0.0, 0.0),
            gripper={"simulated_load": float(holding)},
            shelf_clear=holding,
            simulated_pick=holding,
            gripper_arm=arm,
        )

    async def set_base_motion(self, owner):
        self.owner = owner
        return True

    async def apply_action(self, action, *, arm):
        if self.owner is not None:
            raise RuntimeError("底盘未驻停，拒绝机械臂动作")
        if arm not in ARMS or self.active_arm not in (None, arm):
            raise RuntimeError("执行手臂与当前抓取会话不一致")
        self.active_arm = arm
        self.actions += 1
        if self.actions >= self.config["complete_after_steps"]:
            self.held_item = True

    async def hold(self, *, preserve_grip):
        return True

    async def release_to_operator(self, *, arm):
        if self.owner is not None or arm != self.active_arm or not self.held_item:
            return False
        self.reset_after_fault()
        return True

    def reset_after_fault(self):
        self.actions = 0
        self.held_item = False
        self.active_arm = None
