"""Offline calibration recovery and read-only capture checks; no hardware access."""

import copy
import tempfile
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import AsyncMock, patch

import cv2
import numpy as np

from application.contracts import JOINTS
from hardware.calibrate_wrist import (
    DEFAULT_BOARD,
    base_transform,
    board_spec,
    check_consistency,
    consistency,
    detect,
    handeye_fit,
    intrinsics_fit,
    load_views,
    main,
    make_board,
    paired_capture,
    quaternion_pose,
    read_json,
    sha,
    transform,
    write_json,
)


K = np.array([[1050.0, 0, 638], [0, 1060.0, 476], [0, 0, 1]])
SIZE = [1280, 960]


def pose(rotation, translation):
    return transform(cv2.Rodrigues(np.array(rotation, dtype=float))[0], translation)


def synthetic_poses(count, seed=7):
    rng = np.random.default_rng(seed)
    return [
        pose(
            rng.uniform([-0.5, -0.5, -0.25], [0.5, 0.5, 0.25]),
            [
                -0.075 + rng.uniform(-0.04, 0.04),
                -0.105 + rng.uniform(-0.025, 0.025),
                rng.uniform(0.32, 0.48),
            ],
        )
        for _ in range(count)
    ]


def projected_view(board, camera_board, distortion):
    pixels = cv2.projectPoints(
        board.getChessboardCorners(),
        cv2.Rodrigues(camera_board[:3, :3])[0],
        camera_board[:3, 3],
        K,
        distortion,
    )[0].reshape(-1, 2)
    return dict(ids=list(range(24)), corners=pixels.tolist())


class CalibrationMath(unittest.TestCase):
    def setUp(self):
        self.board = make_board(board_spec())
        self.mount = pose([0.12, -0.08, 0.17], [0.035, -0.018, 0.045])
        self.reference = pose([0.03, 0.08, -0.2], [0.23, -0.1, 0.01])

    def initialize_original_board(self, session):
        source = session.parent / "original-board.json"
        write_json(source, board_spec())
        return main(
            [
                "init",
                "--session",
                str(session),
                "--camera",
                "usb:0",
                "--board",
                str(source),
            ]
        )

    def test_exact_printed_pattern_detects_all_corners(self):
        pattern = self.board.generateImage((1000, 1400))
        image = cv2.copyMakeBorder(
            pattern, 60, 60, 60, 60, cv2.BORDER_CONSTANT, value=255
        )
        ids, _ = detect(image, self.board)
        self.assertEqual(set(ids), set(range(24)))
        adjusted = board_spec(square_mm=29.8)
        self.assertAlmostEqual(adjusted["marker_length_m"], 0.022 * 29.8 / 30)
        with self.assertRaises(ValueError):
            board_spec(dict(board_spec(), squares_y=8))

    def test_intrinsics_recovery_with_lens_distortion_and_rejection(self):
        distortion = np.array([-0.08, 0.025, 0.001, -0.0006, -0.005])
        views = [projected_view(self.board, p, distortion) for p in synthetic_poses(25)]
        fitted = intrinsics_fit(views, self.board, SIZE)
        np.testing.assert_allclose(fitted["K"], K, atol=0.02)
        np.testing.assert_allclose(fitted["D"], distortion, atol=0.002)
        bad = copy.deepcopy(views)
        bad[2]["corners"][5][0] += 40
        with self.assertRaisesRegex(ValueError, "reprojection"):
            intrinsics_fit(bad, self.board, SIZE)
        with self.assertRaisesRegex(ValueError, "coverage"):
            intrinsics_fit([views[0]] * 15, self.board, SIZE)

    def test_handeye_direction_scale_and_independent_board_reference(self):
        boards = synthetic_poses(20)
        tools = [
            self.reference @ np.linalg.inv(c) @ np.linalg.inv(self.mount)
            for c in boards
        ]
        mount, reference, report, _ = handeye_fit(tools, boards)
        np.testing.assert_allclose(mount, self.mount, atol=1e-8)
        np.testing.assert_allclose(reference, self.reference, atol=1e-8)
        check_consistency(report, 5, 2)
        moved_board = self.reference.copy()
        moved_board[0, 3] += 0.020
        heldout_tools = [
            self.reference @ np.linalg.inv(c) @ np.linalg.inv(self.mount)
            for c in synthetic_poses(5, 11)
        ]
        heldout_camera = [
            np.linalg.inv(self.mount) @ np.linalg.inv(g) @ moved_board
            for g in heldout_tools
        ]
        report = consistency(
            [g @ mount @ c for g, c in zip(heldout_tools, heldout_camera)], reference
        )
        self.assertAlmostEqual(report["position_max_mm"], 20)
        with self.assertRaisesRegex(ValueError, "consistency"):
            check_consistency(report, 5, 2)

    def test_parallel_axis_motion_is_rejected(self):
        tools = [pose([0, 0, i * 0.04], [0.1 + i * 0.001, 0, 0.2]) for i in range(15)]
        boards = [
            np.linalg.inv(self.mount) @ np.linalg.inv(g) @ self.reference for g in tools
        ]
        with self.assertRaisesRegex(ValueError, "non-parallel"):
            handeye_fit(tools, boards)

    def test_xyzw_and_nonidentity_station_base(self):
        angle = np.pi / 3
        world_tool = quaternion_pose(
            [0.1, 0.2, 0.3], [0, 0, np.sin(angle / 2), np.cos(angle / 2)]
        )
        np.testing.assert_allclose(
            world_tool, pose([0, 0, angle], [0.1, 0.2, 0.3]), atol=1e-10
        )
        arm = SimpleNamespace(
            base_pose=SimpleNamespace(
                yaw_radians=0.4, position_meters=[0.2, -0.1, 0.05]
            )
        )
        station_base = base_transform(arm)
        local = np.linalg.inv(station_base) @ world_tool
        np.testing.assert_allclose(station_base @ local, world_tool, atol=1e-10)

    def test_capture_resume_resolution_rejection_and_invalidation(self):
        image = cv2.copyMakeBorder(
            self.board.generateImage((1000, 1400)),
            60,
            60,
            60,
            60,
            cv2.BORDER_CONSTANT,
            value=255,
        )
        jpeg = cv2.imencode(".jpg", image)[1].tobytes()
        changed = cv2.imencode(".jpg", cv2.resize(image, (640, 480)))[1].tobytes()
        with tempfile.TemporaryDirectory() as temporary:
            session = Path(temporary) / "session"
            self.assertEqual(self.initialize_original_board(session), 0)
            with (
                patch("builtins.input", side_effect=["", "", ""]),
                patch(
                    "application.capture.photo",
                    AsyncMock(
                        side_effect=[
                            (jpeg, time.time()),
                            (changed, time.time()),
                            (jpeg, time.time()),
                        ]
                    ),
                ),
            ):
                self.assertEqual(
                    main(
                        [
                            "capture",
                            "intrinsics",
                            "--count",
                            "2",
                            "--session",
                            str(session),
                        ]
                    ),
                    0,
                )
            self.assertEqual(len(list((session / "intrinsics").glob("*.json"))), 2)
            self.assertTrue((session / "intrinsics/0002.annotated.jpg").is_file())
            write_json(session / ".robot_calibration.json", {"old": True})
            with (
                patch("builtins.input", return_value=""),
                patch(
                    "application.capture.photo",
                    AsyncMock(return_value=(jpeg, time.time())),
                ),
            ):
                self.assertEqual(
                    main(
                        [
                            "capture",
                            "intrinsics",
                            "--count",
                            "1",
                            "--session",
                            str(session),
                        ]
                    ),
                    0,
                )
            self.assertTrue((session / "intrinsics/0003.json").is_file())
            self.assertFalse((session / ".robot_calibration.json").exists())

    def test_offline_session_solve_validate_export_and_tamper_rejection(self):
        source = self.board.generateImage((1500, 2100))
        outer = np.float32([[0, 0, 0], [0.15, 0, 0], [0.15, 0.21, 0], [0, 0.21, 0]])
        source_corners = np.float32([[0, 0], [1500, 0], [1500, 2100], [0, 2100]])
        with tempfile.TemporaryDirectory() as temporary:
            session = Path(temporary) / "session"
            self.assertEqual(self.initialize_original_board(session), 0)
            info = read_json(session / "session.json")
            info["image_size"] = SIZE
            identity = dict(
                robot="so101-test",
                setup_calibration_sha256="setup",
                station_configuration="config",
            )
            write_json(session / "session.json", info)
            for stage, count, seed in [
                ("intrinsics", 20, 17),
                ("handeye", 18, 21),
                ("validation", 6, 31),
            ]:
                for index, camera_board in enumerate(synthetic_poses(count, seed), 1):
                    destination = cv2.projectPoints(
                        outer,
                        cv2.Rodrigues(camera_board[:3, :3])[0],
                        camera_board[:3, 3],
                        K,
                        np.zeros(5),
                    )[0].reshape(-1, 2)
                    image = cv2.warpPerspective(
                        source,
                        cv2.getPerspectiveTransform(source_corners, destination),
                        tuple(SIZE),
                        borderValue=255,
                    )
                    jpeg = cv2.imencode(".jpg", image)[1].tobytes()
                    # Exercise detector interpolation, not just projected coordinates.
                    ids, corners = detect(image, self.board)
                    target = session / stage / f"{index:04d}"
                    view = dict(
                        camera=info["camera"],
                        image_size=SIZE,
                        board=info["board"],
                        image_sha256=sha(jpeg),
                        ids=ids.tolist(),
                        corners=corners.tolist(),
                    )
                    if stage != "intrinsics":
                        tool = (
                            self.reference
                            @ np.linalg.inv(camera_board)
                            @ np.linalg.inv(self.mount)
                        )
                        view.update(
                            robot_identity=identity,
                            T_base_tool=tool.tolist(),
                            joints_rad=[seed + index * 0.1] * 5,
                        )
                    write_json(target.with_suffix(".json"), view)
                    target.with_suffix(".jpg").write_bytes(jpeg)
            self.assertEqual(main(["intrinsics", "--session", str(session)]), 0)
            # Normal workflow binds the robot after the camera-only intrinsic step.
            info["robot_identity"] = identity
            write_json(session / "session.json", info)
            self.assertEqual(main(["solve", "--session", str(session)]), 0)
            self.assertEqual(main(["validate", "--session", str(session)]), 0)
            fit = read_json(session / "handeye.json")
            np.testing.assert_allclose(fit["T_tool_camera"], self.mount, atol=0.006)
            cache = read_json(session / ".robot_calibration.json")
            self.assertEqual(cache["environment"], "physical")
            self.assertTrue(cache["validation"]["accepted"])
            optics = read_json(session / "wrist-optics-fields.json")
            self.assertEqual(len(optics["distortion"]), 5)
            self.assertEqual(optics["image_size"], SIZE)
            # A failed held-out test must revoke the previously exported cache.
            shifted = np.array(fit["T_base_board"])
            shifted[0, 3] += 0.020
            fit["T_base_board"] = shifted.tolist()
            write_json(session / "handeye.json", fit)
            self.assertEqual(main(["validate", "--session", str(session)]), 1)
            self.assertFalse((session / ".robot_calibration.json").exists())
            self.assertFalse(read_json(session / "validation.json")["accepted"])
            image = session / "handeye/0001.jpg"
            image.write_bytes(b"changed")
            with self.assertRaisesRegex(ValueError, "changed"):
                load_views(session, "handeye", info)


class PhotographedBoard(unittest.TestCase):
    def setUp(self):
        self.photo = Path(__file__).parent / "fixtures/charuco_7x5_6x6_photo.jpg"
        self.image = cv2.imread(str(self.photo))
        self.spec = board_spec(DEFAULT_BOARD)

    def test_photo_and_rotations_match_7x5_6x6_not_original_board(self):
        self.assertEqual((self.spec["squares_x"], self.spec["squares_y"]), (7, 5))
        self.assertEqual(self.spec["dictionary"], "DICT_6X6_50")
        board = make_board(self.spec)
        for turns in range(4):
            with self.subTest(turns=turns):
                image = np.ascontiguousarray(np.rot90(self.image, turns))
                ids, _ = detect(image, board)
                self.assertEqual(set(ids), set(range(24)))
        with self.assertRaisesRegex(ValueError, "visible"):
            detect(self.image, make_board(board_spec()))
        with self.assertRaisesRegex(ValueError, "visible"):
            detect(
                self.image,
                make_board(board_spec(dict(self.spec, squares_x=5, squares_y=7))),
            )

    def test_default_init_and_measured_length_override(self):
        with tempfile.TemporaryDirectory() as temporary:
            session = Path(temporary) / "session"
            self.assertEqual(main(["init", "--session", str(session)]), 0)
            saved = read_json(session / "session.json")["board"]
            self.assertEqual(saved, self.spec)
            self.assertEqual(saved["square_length_m"], 0.020)
            self.assertEqual(saved["marker_length_m"], 0.016)
            measured = board_spec(DEFAULT_BOARD, square_mm=19.9)
            self.assertAlmostEqual(measured["marker_length_m"], 0.8 * 0.0199)
            explicit = board_spec(DEFAULT_BOARD, square_mm=20, marker_mm=15.9)
            self.assertAlmostEqual(explicit["marker_length_m"], 0.0159)

    def test_check_board_is_independent_of_calibration_session(self):
        with tempfile.TemporaryDirectory() as temporary:
            output = Path(temporary) / "checked.jpg"
            self.assertEqual(
                main(["check-board", str(self.photo), "--output", str(output)]), 0
            )
            self.assertTrue(output.is_file())
            self.assertEqual(list(Path(temporary).glob("*.json")), [])


class CapturePairing(unittest.IsolatedAsyncioTestCase):
    def feedback(self):
        return SimpleNamespace(
            arm="arm",
            mode="disabled",
            fault=None,
            active_trip=None,
            interlocks=[],
            measured_joints=[0.0] * 5,
            measured_joint_velocities=[0.0] * 5,
            tool=SimpleNamespace(
                position=[0.1, 0.2, 0.3], quaternion=[0.0, 0.0, 0.0, 1.0]
            ),
            gripper_opening=0.5,
            revision=1,
            base_pose=None,
            sampled_unix_nano=SimpleNamespace(root=round(time.time() * 1e9)),
        )

    async def run_pair(self, before, after, stamp):
        def state(arm):
            return SimpleNamespace(robot="so101-test", joint_names=JOINTS, arms=[arm])

        station = SimpleNamespace(
            state=AsyncMock(side_effect=[state(before), state(after)])
        )
        artifact = SimpleNamespace(
            targets={"arm": SimpleNamespace(configuration_identity="station-config")}
        )
        with (
            patch(
                "application.capture.photo", AsyncMock(return_value=(b"image", stamp))
            ),
            patch(
                "control.sequence.compile_sequence", AsyncMock(return_value=artifact)
            ),
        ):
            return await paired_capture(
                station, "wrist", "so101-test", {"robot": "so101-test"}
            )

    async def test_settled_readonly_pair_uses_actual_pose(self):
        before, after = self.feedback(), self.feedback()
        _, _, result = await self.run_pair(before, after, time.time())
        np.testing.assert_allclose(
            np.array(result["T_base_tool"])[:3, 3], [0.1, 0.2, 0.3]
        )
        self.assertEqual(
            result["robot_identity"]["station_configuration"], "station-config"
        )

    async def test_moving_stale_and_skewed_pairs_rejected(self):
        for problem in ("moving", "drift", "stale", "skew", "velocity", "revision"):
            with self.subTest(problem=problem):
                before, after = self.feedback(), self.feedback()
                stamp = time.time()
                if problem == "moving":
                    before.mode = "moving"
                elif problem == "drift":
                    after.measured_joints[0] = 0.02
                elif problem == "stale":
                    after.sampled_unix_nano.root -= 2_000_000_000
                elif problem == "skew":
                    stamp -= 0.4
                elif problem == "velocity":
                    after.measured_joint_velocities[0] = 0.1
                else:
                    after.revision += 1
                with self.assertRaises(ValueError):
                    await self.run_pair(before, after, stamp)


if __name__ == "__main__":
    unittest.main()
