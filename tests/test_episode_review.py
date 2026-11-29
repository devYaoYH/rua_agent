import json
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import AsyncMock, patch

import cv2
import numpy as np

from application.contracts import Optics, Survey, WristOptics
from application.geometry import intrinsics, triangulate
from hardware.execute import ReplanRequired, StopUnconfirmed, run
from hardware.recording import audit, record
from hardware.vision import check_waypoint_pixels
from simulation.agent_rollout import mj
from simulation.review import calibrate_wrist, locate


class CameraGeometry(unittest.TestCase):
    def setUp(self):
        self.lens = Optics(
            image_size=(320, 240),
            focal_px=(300, 310),
            principal_px=(154, 119),
            distortion=(0.04, -0.001, 0, 0, 0),
        )
        self.points = np.array(
            [[-0.04, 0, 0.4], [0.04, 0, 0.4], [0.04, 0.04, 0.4], [-0.04, 0.04, 0.4]]
        )
        self.wrist = WristOptics(
            **self.lens.model_dump(),
            camera_in_tool_m=(0.03, 0, 0.02),
            camera_to_tool_rotvec=(0.03, -0.07, 0.1),
            markers=[dict(id=3, attached_to="table", corners_m=self.points.tolist())],
        )

    def test_stereo_scale_and_poor_baseline(self):
        for baseline in (0.1, 0.001):
            poses = [(np.zeros(3), np.eye(3)), (np.array([baseline, 0, 0]), np.eye(3))]
            pixels = [
                cv2.projectPoints(
                    self.points - pos,
                    np.zeros(3),
                    np.zeros(3),
                    intrinsics(self.lens),
                    np.array(self.lens.distortion),
                )[0].reshape(4, 2)
                for pos, _ in poses
            ]
            if baseline > 0.01:
                np.testing.assert_allclose(
                    triangulate(pixels, [self.lens] * 2, poses), self.points, atol=1e-8
                )
            else:
                with self.assertRaisesRegex(ValueError, "parallax"):
                    triangulate(pixels, [self.lens] * 2, poses)

    def test_calibrated_camera_uses_tool_mount_and_native_pixels(self):
        model = mj.MjModel.from_xml_string(
            '<mujoco><worldbody><body pos=".1 .2 0"><joint/><geom size=".005"/><site name="arm_gripper_frame"/><camera name="arm_wrist"/></body></worldbody></mujoco>'
        )
        data = mj.MjData(model)
        data.qpos[0] = 0.23
        mj.mj_forward(model, data)
        calibrate_wrist(model, data, self.wrist)
        rotation = data.site("arm_gripper_frame").xmat.reshape(3, 3)
        origin = (
            data.site("arm_gripper_frame").xpos + rotation @ self.wrist.camera_in_tool_m
        )
        np.testing.assert_allclose(data.camera("arm_wrist").xpos, origin)
        point = origin + rotation @ cv2.Rodrigues(
            np.array(self.wrist.camera_to_tool_rotvec)
        )[0] @ [0, 0, 0.1]
        obs = locate(point, model, data, 200, self.wrist)
        self.assertEqual(obs["visibility"], "visible")
        np.testing.assert_allclose(
            obs["sensor_pixel"], self.lens.principal_px, atol=1e-8
        )

    def test_recorded_marker_against_interpolated_film(self):
        def frame(t):
            return dict(
                time_s=t,
                landmarks={
                    f"table.tag3.{i}": dict(
                        visibility="visible", sensor_pixel=[10 * t, i]
                    )
                    for i in range(4)
                },
            )

        frames = [frame(0), frame(1)]
        found = {3: np.array([[5.0, i] for i in range(4)])}
        check_waypoint_pixels(found, self.wrist, frames, [0, 1], 0.5)
        found[3][1, 0] += 7
        with self.assertRaisesRegex(ValueError, "planned wrist view"):
            check_waypoint_pixels(found, self.wrist, frames, [0, 1], 0.5)


class HardwareEvidence(unittest.IsolatedAsyncioTestCase):
    async def test_request_persists_stop_confirmation(self):
        for error, expected, allowed in [
            (ValueError("drift"), ReplanRequired, True),
            (StopUnconfirmed("timeout"), StopUnconfirmed, False),
        ]:
            with tempfile.TemporaryDirectory() as tmp:
                directory = Path(tmp)
                bundle = (
                    SimpleNamespace(source="station"),
                    None,
                    None,
                    None,
                    [None],
                    None,
                    None,
                )
                with (
                    patch("hardware.execute.load_bundle", return_value=bundle),
                    patch("hardware.execute.dispatch", AsyncMock(side_effect=error)),
                ):
                    with self.assertRaises(expected):
                        await run(directory, "execute")
                self.assertIs(
                    json.loads((directory / "replan-request.json").read_bytes())[
                        "ready_for_planning"
                    ],
                    allowed,
                )

    def test_audit_finds_drift_in_recorded_camera(self):
        survey = Survey(camera="fixed", mount="fixed", table_z_m=0, obstacles=[])
        path = np.zeros((3, 9))
        path[:, 0] = [0, 0.1, 0.2]
        arm = SimpleNamespace(
            measured_joints=[0] * 5,
            tool=SimpleNamespace(position=[0, 0, 0], quaternion=[0, 0, 0, 1]),
        )
        images = [
            cv2.imencode(".jpg", np.full((80, 80), i, np.uint8))[1].tobytes()
            for i in (0, 220)
        ]
        with tempfile.TemporaryDirectory() as tmp:
            directory = Path(tmp)
            for stamp, image in zip([1.0, 1.2], images):
                arm.sampled_unix_nano = SimpleNamespace(root=round(stamp * 1e9))
                record(directory, 1, stamp, arm, image)
            report = audit(directory, survey, [path], images[0])
            self.assertEqual(report["checked_frames"], 2)
            self.assertEqual(len(report["violations"]), 1)
            self.assertIn("Scene image drift", report["violations"][0]["detail"])
