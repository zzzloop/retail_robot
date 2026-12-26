from .base import Feedback, RobotHardware


class MockRobot(RobotHardware):
    def __init__(self, config):
        self.config = config
        self.actions = 0
        self.owner = None
        self.held_item = False

    async def ready(self):
        return self.owner is None and not self.held_item

    async def feedback(self, *, images=False):
        return Feedback(
            base_stopped=self.owner is None,
            model_state=[0.0] * self.config["state_dim"],
            joint_positions=(0.0, 0.0),
            joint_velocities=(0.0, 0.0),
            gripper={"simulated_load": float(self.held_item)},
            shelf_clear=self.held_item,
            simulated_pick=self.held_item,
        )

    async def set_base_motion(self, owner):
        self.owner = owner
        return True

    async def apply_action(self, action):
        if self.owner is not None:
            raise RuntimeError("底盘未驻停，拒绝机械臂动作")
        self.actions += 1
        if self.actions >= self.config["complete_after_steps"]:
            self.held_item = True

    async def hold(self, *, preserve_grip):
        return True

    async def release_to_operator(self):
        if self.owner is not None:
            return False
        self.actions = 0
        self.held_item = False
        return True

    def reset_after_fault(self):
        self.actions = 0
        self.held_item = False
