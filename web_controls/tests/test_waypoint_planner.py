"""Read-only planning tests: no robot, leases or motor commands."""

import math
import unittest
from types import SimpleNamespace
from unittest.mock import AsyncMock

from web_controls.gemini_bridge import GateError
from web_controls.service import Controller, PanelError
from .test_gemini_bridge import arm
from web_controls.waypoint_planner import capture, preview, validate_waypoints


def points():
    return [dict(position_mm=[200.,0.,100.], quaternion=[0.,0.,0.,1.]),
            dict(position_mm=[210.,0.,110.], quaternion=[0.,0.,0.,1.])]


class PlanningTests(unittest.IsolatedAsyncioTestCase):
    def setup_station(self, before=None):
        self.before = before or arm()
        self.before.arm = "arm"
        def project(position, orientation, **kwargs):
            return SimpleNamespace(outcome=SimpleNamespace(kind="projected", within_tolerance=True,
                pose=SimpleNamespace(position=position, quaternion=orientation.quaternion, joints=[position[0],0.,0.,0.,0.])))
        self.device = SimpleNamespace(preview_pose=AsyncMock(side_effect=project), state=AsyncMock(return_value=self.before))
        # This station intentionally has no lease, enable or motion methods.
        self.station = SimpleNamespace(arm=lambda name:self.device,
            state=AsyncMock(return_value=SimpleNamespace(arms=[self.before],robot="test-arm")),
            compile_action_sequence=AsyncMock(return_value=SimpleNamespace(kind="compiled",artifact=SimpleNamespace(diagnostics=[]))))

    def test_capture_preserves_measured_provenance_and_gripper(self):
        result = capture(arm(), "test-arm")
        self.assertEqual(result["source"], "measured")
        self.assertEqual(result["position_mm"], [200.,0.,100.])
        self.assertEqual(result["gripper_opening"], .3)
        self.assertTrue(result["sampled_unix_nano"].isdigit())

    async def test_preview_compiles_one_move_with_moving_waypoints_only(self):
        self.setup_station()
        result = await preview(self.station, self.before, points(), 3)
        self.assertEqual(result["status"], "waypoints_checked")
        self.assertFalse(result["execution_available"])
        source = self.station.compile_action_sequence.await_args.args[0]
        self.assertEqual(len(source.steps), 1)
        move = source.steps[0].arms["arm"]
        self.assertEqual(len(move.waypoints), 1)
        self.assertIsNone(move.gripper_opening)
        self.assertEqual(move.goal.joints, [.21,0.,0.,0.,0.])
        self.assertAlmostEqual(move.max_joint_speed, math.radians(3))

    async def test_approximate_preview_never_compiles(self):
        self.setup_station()
        self.device.preview_pose.side_effect = None
        self.device.preview_pose.return_value = SimpleNamespace(outcome=SimpleNamespace(kind="projected",within_tolerance=False))
        with self.assertRaisesRegex(GateError,"Waypoint 1"):
            await preview(self.station,self.before,points(),3)
        self.station.compile_action_sequence.assert_not_awaited()

    async def test_refused_compilation_is_reported(self):
        self.setup_station()
        self.station.compile_action_sequence.return_value = SimpleNamespace(kind="rejected",diagnostics=[SimpleNamespace(detail="native limit")])
        with self.assertRaisesRegex(GateError,"native limit"):
            await preview(self.station,self.before,points(),3)

    async def test_intervening_revision_invalidates_preview(self):
        self.setup_station()
        after = arm(); after.revision += 1
        self.device.state.return_value = after
        with self.assertRaisesRegex(GateError,"revision changed"):
            await preview(self.station,self.before,points(),3)

    async def test_invalid_coordinates_and_speed_never_reach_sdk(self):
        self.setup_station()
        for bad in (True, math.nan, 6, 0):
            with self.assertRaises(GateError): await preview(self.station,self.before,points(),bad)
        p=points();p[0]["position_mm"][0]=math.inf
        with self.assertRaises(GateError): await preview(self.station,self.before,p,3)
        self.device.preview_pose.assert_not_awaited()

    def test_invalid_imported_shapes_are_refused(self):
        for value in ([],points()*13,[{}],True):
            with self.assertRaises(GateError):validate_waypoints(value)
        p=points();p[1]["quaternion"]=[0.,0.,0.,0.]
        with self.assertRaisesRegex(GateError,"unit quaternion"):validate_waypoints(p)

    async def test_panel_capture_without_enabling_or_taking_lease(self):
        self.setup_station(); c=Controller("unused");c.station=self.station
        result=await c.action(dict(action="waypoint_capture",revision=1),"planning-session")
        self.assertEqual(result["robot"],"test-arm")
        self.assertIsNone(c.lease)

    async def test_panel_refuses_disconnected_capture_and_cross_robot_plan(self):
        self.setup_station();c=Controller("unused");c.station=self.station
        with self.assertRaisesRegex(PanelError,"different robot"):
            await c.action(dict(action="waypoint_preview",revision=1,robot="other",waypoints=points()),"planning-session")
        self.before.interlocks=["arm_disconnected"]
        with self.assertRaisesRegex(PanelError,"arm_disconnected"):
            await c.action(dict(action="waypoint_capture",revision=1),"planning-session")
        self.device.preview_pose.assert_not_awaited()


if __name__ == "__main__": unittest.main()
