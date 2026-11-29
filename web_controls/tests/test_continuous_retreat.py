import unittest
import asyncio
import tempfile
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import AsyncMock

from web_controls.continuous_retreat import prepare_retreat
from web_controls.gemini_bridge import Action, GeminiBridge, GateError, scene_blockers
from web_controls.robot_learning import RobotMemory
from .test_gemini_bridge import arm as arm_state, decision


class RetreatTests(unittest.IsolatedAsyncioTestCase):
    async def test_many_planning_samples_form_one_continuous_step(self):
        async def preview(target, orientation, **options):
            return SimpleNamespace(outcome=SimpleNamespace(kind="projected", within_tolerance=True,
                pose=SimpleNamespace(joints=[target[2]]*5)), model_dump=lambda **_: {})
        station = SimpleNamespace(arm=lambda _: SimpleNamespace(preview_pose=preview),
            compile_action_sequence=AsyncMock(return_value=SimpleNamespace(kind="compiled", artifact="plan")))
        arm = SimpleNamespace(tool=SimpleNamespace(position=[.2, 0., .1]), measured_joints=[.1]*5, revision=1)
        artifact, samples = await prepare_retreat(station, arm, 100, dict(max_joint_speed=.08))
        request = station.compile_action_sequence.call_args.args[0]
        self.assertEqual(artifact, "plan")
        self.assertEqual(len(samples), 10)
        self.assertEqual(len(request.steps), 1)
        self.assertEqual(len(request.steps[0].arms["arm"].waypoints), 9)
        self.assertIsNone(request.steps[0].arms["arm"].gripper_opening)

    async def test_approximate_sample_cannot_compile(self):
        station = SimpleNamespace(arm=lambda _: SimpleNamespace(preview_pose=AsyncMock(return_value=
            SimpleNamespace(outcome=SimpleNamespace(kind="projected", within_tolerance=False),
                            model_dump=lambda **_: {}))), compile_action_sequence=AsyncMock())
        arm = SimpleNamespace(tool=SimpleNamespace(position=[.2,0,.1]), measured_joints=[0.]*5, revision=1)
        with self.assertRaisesRegex(ValueError, "approximate"):
            await prepare_retreat(station, arm, 100, {})
        station.compile_action_sequence.assert_not_awaited()

    def test_long_retreat_requires_clear_corridor_empty_gripper_and_depth_evidence(self):
        value = decision()
        value.action = Action(kind="retreat_up", delta_mm=[0,0,100], reason="transit")
        self.assertTrue(scene_blockers(value, True))
        value.scene.retreat_corridor_clear = True
        value.scene.payload_state = "empty"
        self.assertFalse(scene_blockers(value, True))
        self.assertTrue(scene_blockers(value, False))

    def test_long_retreat_cannot_descend_or_move_laterally(self):
        for delta in ([0,0,-100], [20,0,50], [0,0,151], [0,0,5]):
            with self.assertRaises(ValueError):
                Action(kind="retreat_up", delta_mm=delta, reason="invalid")

    async def test_camera_failure_cancels_transit_wait(self):
        with tempfile.TemporaryDirectory() as directory:
            bridge = GeminiBridge(memory=RobotMemory(Path(directory)/"memory.sqlite3"))
            finished = asyncio.Event()
            async def wait():
                try:
                    await asyncio.Event().wait()
                finally:
                    finished.set()
            station = SimpleNamespace(lease_lost=asyncio.Event(),
                arm=lambda _:SimpleNamespace(state=AsyncMock(return_value=arm_state())),
                camera_jpeg=AsyncMock(side_effect=TimeoutError("camera lost")))
            with self.assertRaises(TimeoutError):
                await bridge.wait_for_transit(station, SimpleNamespace(wait=wait), ["wrist"], lambda:True)
            self.assertTrue(finished.is_set())

    async def test_operator_cancel_is_monitored_during_transit(self):
        with tempfile.TemporaryDirectory() as directory:
            bridge = GeminiBridge(memory=RobotMemory(Path(directory)/"memory.sqlite3"))
            async def wait():
                await asyncio.Event().wait()
            station = SimpleNamespace(lease_lost=asyncio.Event())
            with self.assertRaisesRegex(GateError, "canceled"):
                await bridge.wait_for_transit(station, SimpleNamespace(wait=wait), ["wrist"], lambda:False)


if __name__ == "__main__":
    unittest.main()
