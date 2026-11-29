"""Exercise proposal admission and cancellation without physical motor calls."""

import asyncio
import io
import json
import tempfile
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import AsyncMock

from PIL import Image
from pydantic import ValidationError
from hebbian_rua.client.contract.station_api import ArmMode, UnixNanos
from web_controls.robot_learning import RobotMemory

from web_controls.gemini_bridge import (Action, Decision, GateError, GeminiBridge, MAX_PLAN_AGE,
                           Physics, Proposal, Scene, Snapshot, require_unchanged,
                           scene_blockers, scene_changed)


def decision(kind="move", **scene_changes):
    scene = dict(summary="Test workspace", target_fully_visible=True, gripper_visible=True,
        relevant_workspace_visible=True, approach_path_clear=True, human_clearance="clear",
        depth_quality="relative_estimate", missing_view="", target_camera="wrist",
        target_bbox_yxyx=[100, 200, 800, 700])
    scene.update(scene_changes)
    values = {"kind": kind, "reason": "Test one step"}
    if kind in ("move", "probe_up"):
        values["delta_mm"] = [0, 0, 2]
    elif kind == "gripper":
        values["gripper_delta"] = -.02
    return Decision(observation_id="current", scene=Scene(**scene),
        physics=Physics(object_shape="rod", grasp_region_and_mass_distribution="middle barrel",
            forces_and_contact="gravity and friction", uncertainty="estimated depth",
            next_verification="compare object and table motion"), action=Action(**values))


def arm():
    return SimpleNamespace(sampled_unix_nano=UnixNanos(str(time.time_ns())), fault=None,
        active_trip=None, interlocks=[], measured_joints=[0.0]*5, revision=1,
        last_command=None, mode=ArmMode.holding, gripper_opening=.3,
        tool=SimpleNamespace(position=[.2, 0, .1], quaternion=[0., 0., 0., 1.]))


def picture(value=100):
    output = io.BytesIO()
    Image.new("RGB", (128, 72), (value, value, value)).save(output, format="JPEG")
    return output.getvalue()


class PolicyTests(unittest.TestCase):
    def test_grasp_region_visibility_needs_overall_context_and_complete_contact_bounds(self):
        value = decision(target_scope="grasp_region", overall_context_assessed=False)
        self.assertTrue(scene_blockers(value, True))
        value.scene.overall_context_assessed = True
        self.assertEqual(scene_blockers(value, True), [])
        value.scene.target_fully_visible = False
        self.assertTrue(scene_blockers(value, True))
    def test_side_view_recovery_requires_its_own_clear_corridor(self):
        value = decision(target_fully_visible=False, payload_state="empty", view_corridor_clear=False)
        value.action = Action(kind="view_side", delta_mm=[0,8,0], reason="recover occluded neck")
        self.assertTrue(scene_blockers(value, False))
        value.scene.view_corridor_clear = True
        self.assertEqual(scene_blockers(value, False), [])
        value.scene.human_clearance = "unknown"
        self.assertTrue(scene_blockers(value, False))
        for delta in ([1,8,0], [0,8,-1], [0,11,0]):
            with self.assertRaises(ValueError):
                Action(kind="view_side", delta_mm=delta, reason="invalid")
    def test_free_orientation_only_for_empty_non_descending_moves(self):
        value = decision(payload_state="empty")
        value.action = Action(kind="move", delta_mm=[5,0,0], free_orientation=True, reason="reposition")
        self.assertEqual(scene_blockers(value, True), [])
        value.scene.payload_state = "held"
        self.assertTrue(scene_blockers(value, True))
        value.scene.payload_state = "empty"
        value.action.delta_mm[2] = -1
        self.assertTrue(scene_blockers(value, True))
        with self.assertRaises(ValueError):
            Action(kind="stop", free_orientation=True, reason="invalid")
    def test_view_recovery_allows_crop_but_requires_empty_clear_upward_corridor(self):
        value = decision(target_fully_visible=False, relevant_workspace_visible=False,
            missing_view="Bowl cropped", retreat_corridor_clear=True, payload_state="empty", depth_quality="unknown")
        value.action = Action(kind="view_up", delta_mm=[0,0,5], reason="widen view")
        self.assertEqual(scene_blockers(value, False), [])
        value.scene.payload_state = "held"
        self.assertTrue(scene_blockers(value, False))
        value.scene.payload_state = "empty"
        value.scene.retreat_corridor_clear = False
        self.assertTrue(scene_blockers(value, False))

    def test_view_recovery_cannot_approach_or_translate_sideways(self):
        for delta in ([0,0,-1], [1,0,2], [0,0,21]):
            with self.assertRaises(ValueError):
                Action(kind="view_up", delta_mm=delta, reason="invalid")
    def test_cropped_target_blocks_motion_but_clear_view_passes(self):
        self.assertTrue(scene_blockers(decision(target_fully_visible=False), True))
        self.assertEqual(scene_blockers(decision(), True), [])

    def test_unknown_human_clearance_blocks_probe(self):
        self.assertTrue(scene_blockers(decision("probe_up", human_clearance="unknown"), False))
        self.assertEqual(scene_blockers(decision("probe_up", depth_quality="unknown"), False), [])

    def test_model_cannot_invent_metric_depth(self):
        self.assertTrue(scene_blockers(decision(depth_quality="metric_measurement"), True))

    def test_gripper_needs_parallax_evidence(self):
        self.assertTrue(scene_blockers(decision("gripper"), False))
        self.assertEqual(scene_blockers(decision("gripper"), True), [])

    def test_image_edge_overrides_full_visibility_claim(self):
        self.assertTrue(scene_blockers(decision(target_bbox_yxyx=[100,200,1000,700]), True))
        self.assertTrue(scene_blockers(decision(missing_view="Need a side view of the support"), True))

    def test_estimated_descent_limited_to_three_mm(self):
        value = decision()
        value.action = Action(kind="move", delta_mm=[0, 0, -4], reason="descend")
        self.assertTrue(scene_blockers(value, True))
        value.action = Action(kind="move", delta_mm=[0, 0, -3], reason="descend")
        self.assertEqual(scene_blockers(value, True), [])

    def test_invalid_action_inputs_rejected(self):
        for values in [dict(delta_mm=[0,0,float("nan")]), dict(delta_mm=[11,0,0]),
                       dict(delta_mm=[True,0,0]), dict(delta_mm=[0,0,1], unknown=1)]:
            with self.subTest(values=values), self.assertRaises(ValidationError):
                Action(kind="move", reason="invalid", **values)
        with self.assertRaises(ValidationError):
            Action(kind="probe_up", delta_mm=[1,0,1], reason="sideways probe")
        with self.assertRaises(ValidationError):
            Action(kind="stop", delta_mm=[0,0,1], reason="hidden movement")

    def test_new_command_invalidates_old_observation(self):
        before, after = arm(), arm()
        require_unchanged(before, after)
        after.last_command = SimpleNamespace(command_id="another-command")
        with self.assertRaisesRegex(GateError, "command or revision"):
            require_unchanged(before, after)

    def test_gross_scene_change_blocks_execution(self):
        self.assertFalse(scene_changed(picture(100), picture(102)))
        self.assertTrue(scene_changed(picture(100), picture(200)))


class ExecutionTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.bridge = GeminiBridge(memory=RobotMemory(Path(self.directory.name) / "memory.sqlite3"))
        self.bridge.review_experience = AsyncMock()
        self.snapshot = Snapshot("current", time.monotonic(), arm(), {"wrist":picture()}, {})
        self.station = SimpleNamespace(lease_lost=asyncio.Event())
        self.mover = SimpleNamespace(move_to_joints=AsyncMock(), set_gripper=AsyncMock())
        self.lease = SimpleNamespace(arm=lambda _: self.mover)
        self.bridge.capture = AsyncMock(return_value=self.snapshot)

    def propose(self, value):
        self.bridge.proposals["current"] = Proposal(value, self.snapshot, "owner", Path(self.directory.name), True)

    async def test_foreign_session_cannot_consume_proposal(self):
        self.propose(decision("observe"))
        with self.assertRaises(GateError):
            await self.bridge.execute(self.station, None, "current", "other")
        self.assertIn("current", self.bridge.proposals)
        result = await self.bridge.execute(self.station, None, "current", "owner")
        self.assertFalse(result["executed"])
        with self.assertRaises(GateError):
            await self.bridge.execute(self.station, None, "current", "owner")

    async def test_expired_proposal_cannot_move(self):
        self.snapshot.captured_monotonic -= MAX_PLAN_AGE + 1
        self.propose(decision())
        with self.assertRaisesRegex(GateError, "expired"):
            await self.bridge.execute(self.station, self.lease, "current", "owner")
        self.mover.move_to_joints.assert_not_awaited()

    async def test_approximate_preview_cannot_move(self):
        preview = SimpleNamespace(outcome=SimpleNamespace(kind="projected", within_tolerance=False),
                                  model_dump_json=lambda **_: "{}")
        self.station.arm = lambda _: SimpleNamespace(preview_pose=AsyncMock(return_value=preview))
        self.propose(decision())
        with self.assertRaisesRegex(GateError, "exact pose"):
            await self.bridge.execute(self.station, self.lease, "current", "owner")
        self.mover.move_to_joints.assert_not_awaited()

    async def test_stop_during_preview_fences_command_admission(self):
        allowed = True
        async def preview(*args, **kwargs):
            nonlocal allowed
            allowed = False
            return SimpleNamespace(outcome=SimpleNamespace(kind="projected", within_tolerance=True,
                pose=SimpleNamespace(joints=[.01]*5)), model_dump_json=lambda **_: "{}")
        self.station.arm = lambda _: SimpleNamespace(preview_pose=preview)
        self.propose(decision())
        with self.assertRaisesRegex(GateError, "Canceled before"):
            await self.bridge.execute(self.station, self.lease, "current", "owner", valid=lambda:allowed)
        self.mover.move_to_joints.assert_not_awaited()

    async def test_exact_fresh_proposal_executes_one_bounded_command(self):
        preview = SimpleNamespace(outcome=SimpleNamespace(kind="projected", within_tolerance=True,
            pose=SimpleNamespace(joints=[.01]*5)), model_dump_json=lambda **_: "{}")
        self.station.arm = lambda _: SimpleNamespace(preview_pose=AsyncMock(return_value=preview))
        self.mover.move_to_joints.return_value = SimpleNamespace(completed=True, was_limited=False,
            outcome=SimpleNamespace(value="completed"), detail="Reached target",
            record=SimpleNamespace(model_dump=lambda **_: {"phase":"finished"}))
        self.propose(decision())
        result = await self.bridge.execute(self.station, self.lease, "current", "owner")
        self.assertTrue(result["executed"])
        self.assertEqual(result["outcome"], "completed")
        self.mover.move_to_joints.assert_awaited_once()
        self.assertNotIn("current", self.bridge.proposals)

    async def test_preview_failure_is_learned_as_blocked_not_physical_failure(self):
        preview = SimpleNamespace(outcome=SimpleNamespace(kind="projected", within_tolerance=False),
                                  model_dump_json=lambda **_: "{}")
        self.station.arm = lambda _: SimpleNamespace(preview_pose=AsyncMock(return_value=preview))
        self.propose(decision())
        with self.assertRaises(GateError):
            await self.bridge.execute(self.station, self.lease, "current", "owner")
        episode = self.bridge.memory.episode("current")
        self.assertFalse(episode["attempted"])
        self.assertEqual(episode["outcome"]["status"], "blocked")
        self.assertEqual(episode["review"]["verdict"], "uncertain")

    async def test_command_completion_does_not_self_label_task_success(self):
        preview = SimpleNamespace(outcome=SimpleNamespace(kind="projected", within_tolerance=True,
            pose=SimpleNamespace(joints=[.01]*5)), model_dump_json=lambda **_: "{}")
        self.station.arm = lambda _: SimpleNamespace(preview_pose=AsyncMock(return_value=preview))
        self.mover.move_to_joints.return_value = SimpleNamespace(completed=True, was_limited=False,
            outcome=SimpleNamespace(value="completed"), detail="Reached target",
            record=SimpleNamespace(model_dump=lambda **_: {}))
        self.propose(decision())
        await self.bridge.execute(self.station, self.lease, "current", "owner")
        self.assertTrue(self.bridge.memory.episode("current")["attempted"])
        self.assertEqual(self.bridge.memory.episode("current")["review"]["verdict"], "uncertain")


if __name__ == "__main__":
    unittest.main()
