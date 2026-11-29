"""Local 3D stream admission, deadman, exact IK and lease fencing, without hardware."""

import asyncio
import copy
import math
import tempfile
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import AsyncMock

from hebbian_rua.client.contract.station_api import ArmMode

from web_controls.gemini_bridge import GateError
from web_controls.service import Controller, PanelError
from web_controls.robot_learning import RobotMemory
from web_controls.teleop import (
    direction,
    next_target,
    smooth_velocity,
    tracking_target,
    CONTROL_PERIOD,
    ACCELERATION_MM_S2,
)
from .test_gemini_bridge import arm


class VectorTests(unittest.TestCase):
    def test_velocity_ramp_bounds_start_and_direction_reversal(self):
        velocity = [0.0, 0.0, 0.0]
        for vector in ([1.0, 0.0, 0.0],) * 10 + ([-1.0, 0.0, 0.0],) * 10:
            updated = smooth_velocity(velocity, vector, 5, CONTROL_PERIOD)
            self.assertLessEqual(
                math.dist(updated, velocity),
                ACCELERATION_MM_S2 * CONTROL_PERIOD + 1e-12,
            )
            self.assertLessEqual(math.hypot(*updated), 5)
            velocity = updated

    def test_slow_tracking_does_not_accumulate_a_stop_inducing_target(self):
        target, measured, unbounded = [0.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]
        for _ in range(200):
            previous = target
            # A follower that can manage only 1 mm/s against 5 mm/s input.
            measured[0] += min(
                max(0.0, target[0] - measured[0]), 0.001 * CONTROL_PERIOD
            )
            target = tracking_target(target, measured, [5.0, 0.0, 0.0], CONTROL_PERIOD)
            unbounded = next_target(unbounded, [1.0, 0.0, 0.0], 5, CONTROL_PERIOD)
            self.assertLess(math.dist(target, measured), 0.0031)
            self.assertLessEqual(
                math.dist(target, previous), 0.005 * CONTROL_PERIOD + 1e-12
            )
        self.assertGreater(math.dist(unbounded, measured), 0.006)
        self.assertGreater(measured[0], 0.007)

    def test_hard_tracking_drift_still_stops_and_reverse_input_is_allowed(self):
        with self.assertRaisesRegex(GateError, "6 mm"):
            tracking_target(
                [0.007, 0.0, 0.0], [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], CONTROL_PERIOD
            )
        self.assertLess(
            tracking_target(
                [0.003, 0.0, 0.0], [0.0, 0.0, 0.0], [-3.0, 0.0, 0.0], CONTROL_PERIOD
            )[0],
            0.003,
        )

    def test_three_axes_share_one_speed_bound_and_frame_time_is_capped(self):
        vector = direction([1.0, 1.0, 1.0])
        self.assertAlmostEqual(math.dist(vector, [0, 0, 0]), 1.0)
        target = next_target([0, 0, 0], vector, 5, 10)
        self.assertAlmostEqual(math.dist(target, [0, 0, 0]), 0.0005)
        for value in ([math.nan, 0, 0], [2, 0, 0], [True, 0, 0], [0, 0], None):
            with self.assertRaises(GateError):
                direction(value)


class StreamTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.current = arm()
        self.current.arm = "arm"
        self.current.active_command = None
        self.current.measured_joints = [0.2, 0.0, 0.1, 0.0, 0.0]
        self.c = Controller("unused")
        self.c.owner = "operator-session"
        self.c.heartbeat = time.monotonic()
        self.c.camera = b"synthetic"
        self.c.camera_error = None
        self.c.camera_time = time.monotonic()
        self.c.camera_source_time = time.time()
        self.c.gemini.memory = RobotMemory(Path(self.directory.name) / "memory.sqlite3")
        self.result = SimpleNamespace(
            completed=True,
            was_limited=False,
            outcome=SimpleNamespace(value="completed"),
            detail=None,
            record=SimpleNamespace(model_dump=lambda **_: {}),
        )
        self.stop = AsyncMock(return_value=self.result)

        async def preview(position, orientation, **kwargs):
            return SimpleNamespace(
                outcome=SimpleNamespace(
                    kind="projected",
                    within_tolerance=True,
                    pose=SimpleNamespace(
                        position=list(position), joints=list(position) + [0.0, 0.0]
                    ),
                )
            )

        self.preview = AsyncMock(side_effect=preview)
        self.device = SimpleNamespace(
            state=AsyncMock(side_effect=lambda: self.current),
            stop=self.stop,
            preview_pose=self.preview,
        )
        self.c.station = SimpleNamespace(
            lease_lost=asyncio.Event(),
            state=AsyncMock(side_effect=lambda: SimpleNamespace(arms=[self.current])),
            arm=lambda _: self.device,
        )
        accepted = SimpleNamespace(
            status="accepted",
            records=[
                SimpleNamespace(record=SimpleNamespace(command_id="stream-command"))
            ],
        )

        async def send(*args, **kwargs):
            self.current = copy.deepcopy(self.current)
            self.current.mode = ArmMode.moving
            self.current.active_command = SimpleNamespace(command_id="stream-command")
            return accepted

        async def update(operation, sequence, joints, **kwargs):
            self.current = copy.deepcopy(self.current)
            self.current.tool.position = list(joints[:3])
            self.current.measured_joints = list(joints)
            return accepted

        self.send = AsyncMock(side_effect=send)
        self.update = AsyncMock(side_effect=update)
        self.c.lease = SimpleNamespace(send=self.send, update_stream_goal=self.update)
        self.gesture = "synthetic-gesture-123456"

    async def asyncTearDown(self):
        if self.c.teleop.active:
            await self.c.teleop.stop(self.gesture, "operator-session")
        if self.c.teleop.task:
            await asyncio.wait_for(self.c.teleop.task, 1)

    async def start(self):
        return await self.c.action(
            dict(
                action="teleop_start", gesture_id=self.gesture, revision=1, speed_mm_s=3
            ),
            "operator-session",
        )

    async def input(self, sequence=1, vector=None):
        return await self.c.action(
            dict(
                action="teleop_update",
                gesture_id=self.gesture,
                sequence=sequence,
                held=True,
                direction=vector or [1.0, 1.0, 1.0],
            ),
            "operator-session",
        )

    async def test_one_native_stream_receives_xyz_updates_and_release_stops(self):
        await self.start()
        await self.input()
        await asyncio.sleep(0.2)
        await self.c.action(
            dict(action="teleop_stop", gesture_id=self.gesture), "operator-session"
        )
        await self.c.teleop.task
        self.send.assert_awaited_once()
        self.assertGreaterEqual(self.update.await_count, 1)
        self.stop.assert_awaited()
        sent = self.update.await_args.args[2]
        self.assertTrue(all(b > a for a, b in zip([0.2, 0.0, 0.1], sent[:3])))
        self.assertNotIn("gripper_opening", self.update.await_args.kwargs)
        self.assertAlmostEqual(
            self.send.await_args.args[1].max_joint_speed, math.radians(3)
        )

    async def test_lost_input_stops_without_a_browser_stop_request(self):
        await self.start()
        await asyncio.wait_for(self.c.teleop.task, 1)
        self.stop.assert_awaited()
        self.assertIn("timed out", self.c.teleop.notice)

    async def test_operator_release_is_not_reported_as_lease_failure(self):
        await self.start()
        await self.input()
        await self.c.teleop.stop(self.gesture, "operator-session")
        await self.c.teleop.task
        self.assertNotIn("lease lost", self.c.teleop.notice.lower())
        self.assertFalse(self.c.station.lease_lost.is_set())
        self.assertIsNotNone(self.c.lease)

    async def test_approximate_ik_stops_before_any_goal_update(self):
        self.preview.side_effect = None
        self.preview.return_value = SimpleNamespace(
            outcome=SimpleNamespace(kind="projected", within_tolerance=False)
        )
        await self.start()
        await self.input()
        await asyncio.wait_for(self.c.teleop.task, 1)
        self.update.assert_not_awaited()
        self.stop.assert_awaited()

    async def test_release_before_admission_prevents_stream_submission(self):
        begun, resume = asyncio.Event(), asyncio.Event()

        async def state():
            begun.set()
            await resume.wait()
            return SimpleNamespace(arms=[self.current])

        self.c.station.state = state
        task = asyncio.create_task(self.start())
        await begun.wait()
        await self.c.teleop.stop(self.gesture, "operator-session")
        resume.set()
        with self.assertRaises(PanelError):
            await task
        self.send.assert_not_awaited()

    async def test_lease_loss_does_not_stop_a_replacement_controller(self):
        await self.start()
        await self.input()
        await asyncio.sleep(0.03)
        self.c.station.lease_lost.set()
        await asyncio.wait_for(self.c.teleop.task, 1)
        self.stop.assert_not_awaited()

    async def test_invalid_input_stops_and_old_sequence_cannot_replace_new_input(self):
        await self.start()
        await self.input(sequence=2)
        result = await self.input(sequence=1, vector=[-1.0, 0.0, 0.0])
        self.assertFalse(result["accepted"])
        with self.assertRaises(PanelError):
            await self.input(sequence=3, vector=[math.nan, 0.0, 0.0])
        self.stop.assert_awaited()

    async def test_released_id_cannot_start_later_and_disable_is_blocked_while_active(
        self,
    ):
        await self.c.teleop.stop(self.gesture, "operator-session")
        with self.assertRaises(PanelError):
            await self.start()
        self.gesture = "second-gesture-123456"
        await self.start()
        with self.assertRaisesRegex(PanelError, "Release the 3D"):
            await self.c.action(
                dict(action="disable", supported=True, revision=1), "operator-session"
            )


if __name__ == "__main__":
    unittest.main()
