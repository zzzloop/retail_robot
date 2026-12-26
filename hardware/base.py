from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from typing import Any


@dataclass
class Feedback:
    base_stopped: bool | None
    model_state: Any = None
    images: dict[str, Any] = field(default_factory=dict)
    joint_positions: tuple[float, ...] | None = None
    joint_velocities: tuple[float, ...] | None = None
    gripper: dict[str, float] = field(default_factory=dict)
    shelf_clear: bool | None = None
    simulated_pick: bool = False
    gripper_arm: str | None = None


class RobotHardware(ABC):
    @abstractmethod
    async def ready(self) -> bool:
        """Check real hardware readiness and operator arm/clearance before accepting a task."""

    @abstractmethod
    async def feedback(self, *, images: bool = False, arm: str | None = None) -> Feedback:
        """Return fresh state and frames. For arm-specific feedback, set gripper_arm to the measured side."""

    @abstractmethod
    async def set_base_motion(self, owner: str | None) -> bool:
        """Select exactly one owner ('manual', 'external', 'mock'), or inhibit all motion."""

    @abstractmethod
    async def apply_action(self, action: tuple[float, ...], *, arm: str) -> None:
        """Move only the selected arm and gripper. Keep the opposite arm and gripper in hold."""

    @abstractmethod
    async def hold(self, *, preserve_grip: bool) -> bool:
        """Hold both arms, preserving the grippers when requested without a new pick action."""

    @abstractmethod
    async def release_to_operator(self, *, arm: str) -> bool:
        """Open only the selected gripper after the handover interlocks pass."""

    async def camera_previews(self) -> dict[str, bytes]:
        """Optional cached JPEG snapshots of head, left_wrist and right_wrist."""
        return {}

    async def place_product(self) -> None:
        """Reserved for a separately implemented and validated placement skill."""
        raise NotImplementedError("商品放置技能尚未接入")
