import asyncio
import unittest
from time import monotonic

from hardware.base import Feedback
from hardware.mock import MockRobot
from navigation.manual import ManualNavigation
from task_engine import TaskEngine
from vla.client import PROMPTS, validate_prompt
from vla.completion import CompletionDetector, pick_settings
from vla.executor import ActionExecutor


class ExecutorTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        self.executor = ActionExecutor({
            "action_dim": 2, "action_horizon": 3, "execute_steps": 2,
            "control_hz": 45, "action_max_age_seconds": 0.5,
        })
        self.chunk = [[0.0, 1.0]] * 3

    async def test_pacing_and_discarding_tail(self):
        session = self.executor.begin()
        self.executor.load(session, self.chunk, monotonic())
        self.assertEqual(self.executor.pop(session), (0.0, 1.0))
        await self.executor.wait_for_step()
        self.assertEqual(self.executor.pop(session), (0.0, 1.0))
        self.assertFalse(self.executor.pending)

    async def test_stopped_session_and_stale_or_invalid_actions(self):
        first = self.executor.begin()
        self.executor.load(first, self.chunk, monotonic())
        self.executor.stop()
        self.assertFalse(self.executor.pending)
        new_session = self.executor.begin()
        with self.assertRaisesRegex(RuntimeError, "会话"):
            self.executor.load(first, self.chunk, monotonic())
        with self.assertRaisesRegex(RuntimeError, "过期"):
            self.executor.load(new_session, self.chunk, monotonic() - 1)
        with self.assertRaisesRegex(ValueError, "维度"):
            self.executor.load(new_session, [[1.0]] * 3, monotonic())
        with self.assertRaisesRegex(ValueError, "数值"):
            self.executor.load(new_session, [[1.0, float("nan")]] * 3, monotonic())


class InterlockTests(unittest.IsolatedAsyncioTestCase):
    async def test_selected_gripper_is_the_only_gripper_that_can_release(self):
        robot = MockRobot({"state_dim": 3, "complete_after_steps": 1})
        for arm, other in (("left", "right"), ("right", "left")):
            await robot.apply_action((0.0, 0.0), arm=arm)
            self.assertTrue((await robot.feedback(arm=arm)).simulated_pick)
            self.assertFalse((await robot.feedback(arm=other)).simulated_pick)
            with self.assertRaises(RuntimeError):
                await robot.apply_action((0.0, 0.0), arm=other)
            self.assertFalse(await robot.release_to_operator(arm=other))
            self.assertTrue(await robot.release_to_operator(arm=arm))

    async def test_prompt_and_transport_settings_are_tied_to_selected_arm(self):
        prompt = PROMPTS["chips_blue"]["left"]
        self.assertEqual(validate_prompt("chips_blue", "left", prompt), prompt)
        with self.assertRaises(ValueError):
            validate_prompt("chips_blue", "right", prompt)
        pick = {"transport_joints": [0.0], "arm_profiles": {"left": {"transport_joints": [1.0]}}}
        self.assertEqual(pick_settings(pick, "left")["transport_joints"], [1.0])
        self.assertEqual(pick_settings(pick, "right")["transport_joints"], [0.0])

    async def test_other_arm_feedback_is_rejected(self):
        class MixedUpFeedback(MockRobot):
            async def feedback(self, *, images=False, arm=None):
                return Feedback(base_stopped=True, gripper_arm="right")

        config = {"navigation_mode": "mock", "hardware_mode": "mock", "hardware_call_timeout_seconds": 1}
        engine = TaskEngine(config, None, MixedUpFeedback({}), None, None, lambda: True)
        with self.assertRaisesRegex(RuntimeError, "反馈侧"):
            await engine._pick_feedback("left")

    async def test_manual_accepts_only_current_target(self):
        nav = ManualNavigation()
        shelf = asyncio.create_task(nav.navigate_to("shelf_1"))
        await asyncio.sleep(0)
        self.assertFalse(nav.confirm_arrival("counter"))
        self.assertFalse(shelf.done())
        self.assertTrue(nav.confirm_arrival("shelf_1"))
        await shelf
        counter = asyncio.create_task(nav.navigate_to("counter"))
        await asyncio.sleep(0)
        self.assertFalse(nav.confirm_arrival("shelf_1"))
        await nav.cancel()
        with self.assertRaises(RuntimeError):
            await counter

    async def test_manual_confirmation_still_checks_feedback(self):
        detector = CompletionDetector({
            "mode": "manual", "stable_samples": 1,
            "transport_joints": [0.0], "joint_tolerance": 0.05, "max_joint_speed": 0.1,
        }, 0.01)
        self.assertFalse(detector.observe(Feedback(None), operator_confirmed=True))
        feedback = Feedback(True, joint_positions=(0.0,), joint_velocities=(0.0,), shelf_clear=False)
        self.assertFalse(detector.observe(feedback, operator_confirmed=True))
        feedback.shelf_clear = True
        self.assertFalse(detector.observe(feedback))
        self.assertTrue(detector.observe(feedback, operator_confirmed=True))
