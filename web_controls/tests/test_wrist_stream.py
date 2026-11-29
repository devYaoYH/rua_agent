import asyncio
import time
import unittest
from types import SimpleNamespace
from unittest.mock import AsyncMock, patch
from uuid import uuid4

from pydantic import ValidationError

from robotics_tools.catalog import WristMoveInput
from robotics_tools.hosted import function_tools
from web_controls.service import Controller, PanelError
from web_controls.wrist_stream import HeldDirection, RENEW_TIMEOUT


class HoldTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        self.c = Controller("unused")
        self.c.owner = "operator"
        self.c.lease = SimpleNamespace(cancel_operation=AsyncMock())
        result = SimpleNamespace(
            completed=True,
            outcome=SimpleNamespace(value="completed"),
            detail="",
            was_limited=False,
            record=SimpleNamespace(model_dump=lambda **kw: {}),
        )
        self.c.station = SimpleNamespace(
            lease_lost=asyncio.Event(),
            arm=lambda _: SimpleNamespace(stop=AsyncMock(return_value=result)),
            wait_for_state=AsyncMock(),
        )
        self.c.wrist = SimpleNamespace(target="simulation")
        self.c.camera_error = None
        self.c.camera_time = self.c.heartbeat = time.monotonic()
        self.c.recent_frames.append(("image", self.c.camera_time))
        self.payload = {
            "action": "hold_start",
            "gesture": str(uuid4()),
            "frame": "image",
            "direction": "right",
            "generation": 0,
            "revision": 1,
        }

    async def test_release_arriving_first_fences_late_start(self):
        await self.c.action(self.payload | {"action": "hold_end"}, "operator")
        with self.assertRaisesRegex(PanelError, "Stale"):
            await self.c.action(self.payload, "operator")
        self.assertIsNone(self.c.held)

    async def test_renewal_bound_to_gesture_owner_and_live_view(self):
        with patch.object(HeldDirection, "run", AsyncMock()):
            await self.c.action(self.payload, "operator")
            held = self.c.held
            for session, fields in [
                ("other", {}),
                ("operator", {"frame": "expired"}),
                ("operator", {"gesture": str(uuid4())}),
            ]:
                with self.assertRaises(PanelError):
                    await self.c.action(
                        self.payload | {"action": "hold_renew"} | fields, session
                    )
            held.renewed -= RENEW_TIMEOUT + 1
            self.assertFalse(held.valid(self.c))
            with self.assertRaisesRegex(PanelError, "ended"):
                await self.c.action(self.payload | {"action": "hold_renew"}, "operator")
            await self.c.action(self.payload | {"action": "hold_end"}, "operator")
            self.c.lease.cancel_operation.assert_awaited_once_with(held.id)
            self.assertIsNone(self.c.held)

    def test_agent_contract(self):
        self.assertIn(
            "robotics_wrist_move", {tool["name"] for tool in function_tools()}
        )
        for d in (0, 2.1):
            with self.assertRaises(ValidationError):
                WristMoveInput(direction="up", duration_s=d, expected_revision=0)


class PosePreviewTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        from web_controls.wrist_stream import WristGeometry
        from hebbian_rua.client.contract.station_api import ProjectedPose, ProjectedPoseOutcome

        self.geometry = WristGeometry("simulation")
        # Measured SO-101 pose that originally rejected a 5 mm upward request.
        self.q = [-0.0972728, -1.2161019, 1.2405582, 1.2646819, -1.6441049]
        self.origin = [0.155317, 0.0118601, 0.0229411]
        self.arm = SimpleNamespace(measured_joints=self.q, tool=SimpleNamespace(position=self.origin))
        self.rpc = AsyncMock()
        self.station = SimpleNamespace(arm=lambda _: SimpleNamespace(preview_pose=self.rpc))

        def projection(error, ok, reason=None):
            pose = ProjectedPose.model_construct(position_error_meters=error, joints=self.q, position=self.origin)
            return SimpleNamespace(outcome=ProjectedPoseOutcome(pose=pose, within_tolerance=ok, reason=reason))
        self.projection = projection

    def test_calibrated_feedback_reproduces_station_tool(self):
        import numpy as np
        np.testing.assert_allclose(self.geometry.pose(self.q)["links"][-1], self.origin, atol=1e-6)

    async def test_retries_smaller_reachable_lift(self):
        self.rpc.side_effect = [self.projection(.00196, False, "Not reachable exactly: joint limit"), self.projection(.00030, True)]
        self.assertEqual(await self.geometry.goal(self.station, self.arm, "raise"), self.q)
        attempts = self.geometry.last_preview["attempts"]
        self.assertEqual([a["step_mm"] for a in attempts], [5, 2])
        self.assertAlmostEqual(attempts[1]["requested"][2], self.origin[2] + .002)
        self.assertEqual(self.geometry.last_preview["status"], "Shorter step within tolerance")

    async def test_guard_rejection_is_terminal(self):
        self.rpc.return_value = self.projection(.002, False, "limited to the last collision-free sample")
        with self.assertRaisesRegex(ValueError, "collision-free"):
            await self.geometry.goal(self.station, self.arm, "raise")
        self.rpc.assert_awaited_once()

    async def test_shorter_step_still_enforces_relative_error(self):
        self.rpc.side_effect = [self.projection(.00196, False, "Not reachable exactly: joint limit"), self.projection(.0006, True)]
        with self.assertRaisesRegex(ValueError, "2 mm request missed by 0.60 mm"):
            await self.geometry.goal(self.station, self.arm, "raise")

    async def test_branch_jump_uses_fresh_smaller_oriented_preview(self):
        import math
        first = self.projection(.00286, False, "Not reachable exactly: joint limit")
        jump = self.projection(.00048, True)
        far = self.q.copy()
        far[-1] += math.radians(47)
        nearby = self.projection(.00018, True)
        jump = SimpleNamespace(outcome=jump.outcome.model_copy(update={
            "pose": jump.outcome.pose.model_copy(update={"joints": far})}))
        self.rpc.side_effect = [first, jump, nearby]
        q = await self.geometry.goal(self.station, self.arm, "raise")
        self.assertEqual(q, self.arm.measured_joints)
        attempts = self.geometry.last_preview["attempts"]
        self.assertEqual([a["step_mm"] for a in attempts], [5, 2, 1])
        self.assertIn("wrist_roll would change +47.0°", attempts[1]["joint_reason"])
        self.assertIsNotNone(self.rpc.await_args.args[1])

    def test_distinguishes_calibrated_limit_from_branch_jump(self):
        import numpy as np
        q = np.array(self.q)
        target = q.copy()
        target[3] = self.geometry.limits[1,3]+.01
        with self.assertRaisesRegex(ValueError, "wrist_flex.*outside calibrated range"):
            self.geometry.check_goal(target, q)
