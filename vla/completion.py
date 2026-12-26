from math import isfinite
from time import monotonic


def pick_settings(config, arm):
    return {**config, **config.get("arm_profiles", {}).get(arm, {})}


class CompletionDetector:
    def __init__(self, config, period):
        self.config = config
        self.mode = config["mode"]
        self.period = period
        self.reset()

    def reset(self):
        self.samples = 0
        self.last_sample = -float("inf")

    def check_pose(self, feedback):
        goal = self.config["transport_joints"]
        if goal is None:
            return True
        positions = feedback.joint_positions
        velocities = feedback.joint_velocities
        if positions is None or velocities is None or len(positions) != len(goal) or len(velocities) != len(goal):
            return False
        return (
            all(isfinite(p) and abs(p - g) <= self.config["joint_tolerance"] for p, g in zip(positions, goal))
            and all(isfinite(v) and abs(v) <= self.config["max_joint_speed"] for v in velocities)
        )

    def observe(self, feedback, operator_confirmed=False):
        if self.mode == "manual":
            result = operator_confirmed and feedback.shelf_clear is not False
        elif self.mode == "mock":
            result = feedback.simulated_pick and feedback.shelf_clear is True
        else:
            result = feedback.shelf_clear is True and all(
                key in feedback.gripper and isfinite(feedback.gripper[key])
                and limits[0] <= feedback.gripper[key] <= limits[1]
                for key, limits in self.config["gripper_ranges"].items()
            )
        if not (feedback.base_stopped is True and result and self.check_pose(feedback)):
            self.reset()
            return False
        now = monotonic()
        if now - self.last_sample >= self.period * 0.9:
            self.samples += 1
            self.last_sample = now
        return self.samples >= self.config["stable_samples"]
