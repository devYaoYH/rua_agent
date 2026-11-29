"""ChArUco intrinsics and eye-in-hand calibration for the project's SO-101/RUA setup.

Run with ``python -m hardware.calibrate_wrist --help``. Capture is read-only:
RUA continues to own the motor bus; this process never enables or moves the arm.
T_A_B maps B coordinates into A; lengths are metres, rotations radians.
"""

from __future__ import annotations

import argparse
import asyncio
from contextlib import AsyncExitStack
from datetime import datetime, timezone
import hashlib
import importlib.util
import json
from pathlib import Path
import sys
import time

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_SESSION = ROOT / "hardware/local/so101-wrist"
DEFAULT_BOARD = ROOT / "hardware/boards/charuco_7x5_6x6_50.json"
STAGES = ("intrinsics", "handeye", "validation")
MAX_SKEW_S = 0.12
MIN_CORNERS = 12


def read_json(path):
    return json.loads(Path(path).read_text())


def write_json(path, value):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(json.dumps(value, indent=2, allow_nan=False) + "\n")
    temporary.replace(path)


def sha(data):
    return hashlib.sha256(data).hexdigest()


def now():
    return datetime.now(timezone.utc).isoformat()


def board_spec(source=None, square_mm=None, marker_mm=None):
    spec = {
        "squares_x": 5,
        "squares_y": 7,
        "square_length_m": 0.030,
        "marker_length_m": 0.022,
        "dictionary": "DICT_4X4_50",
        "marker_ids": list(range(17)),
        "marker_border_bits": 1,
        "legacy_pattern": False,
    }
    if source is not None:
        raw = source if isinstance(source, dict) else read_json(source)
        spec.update({key: raw[key] for key in spec if key in raw})
    if square_mm is not None:
        ratio = spec["marker_length_m"] / spec["square_length_m"]
        spec["square_length_m"] = square_mm / 1000
        spec["marker_length_m"] = square_mm / 1000 * ratio
    if marker_mm is not None:
        spec["marker_length_m"] = marker_mm / 1000
    if (
        (spec["squares_x"], spec["squares_y"]) not in ((5, 7), (7, 5))
        or spec["dictionary"] not in ("DICT_4X4_50", "DICT_6X6_50")
        or spec["marker_ids"] != list(range(17))
        or spec["marker_border_bits"] != 1
        or spec["legacy_pattern"]
        or not 0 < spec["marker_length_m"] < spec["square_length_m"] < 0.1
    ):
        raise ValueError(
            "Expected a modern 5x7 or 7x5 board, DICT_4X4_50 or DICT_6X6_50, IDs 0-16"
        )
    return spec


def make_board(spec):
    board = cv2.aruco.CharucoBoard(
        (spec["squares_x"], spec["squares_y"]),
        spec["square_length_m"],
        spec["marker_length_m"],
        cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, spec["dictionary"])),
    )
    board.setLegacyPattern(False)
    return board


def transform(rotation, translation):
    pose = np.eye(4)
    pose[:3, :3] = rotation
    pose[:3, 3] = np.asarray(translation).reshape(3)
    return checked_transform(pose)


def checked_transform(value):
    pose = np.asarray(value, dtype=float)
    if (
        pose.shape != (4, 4)
        or not np.isfinite(pose).all()
        or not np.allclose(pose[3], [0, 0, 0, 1], atol=1e-7)
        or not np.allclose(pose[:3, :3].T @ pose[:3, :3], np.eye(3), atol=1e-5)
        or not np.isclose(np.linalg.det(pose[:3, :3]), 1, atol=1e-5)
    ):
        raise ValueError("Invalid rigid transform")
    return pose


def quaternion_pose(position, xyzw):
    q = np.asarray(xyzw, dtype=float)
    if (
        q.shape != (4,)
        or not np.isfinite(q).all()
        or not np.isclose(np.linalg.norm(q), 1, atol=0.001)
    ):
        raise ValueError("Expected a unit quaternion in RUA x,y,z,w order")
    x, y, z, w = q / np.linalg.norm(q)
    cross = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return transform(np.eye(3) + 2 * w * cross + 2 * cross @ cross, position)


def base_transform(arm):
    if arm.base_pose is None:
        return np.eye(4)
    return transform(
        cv2.Rodrigues(np.array([0.0, 0.0, arm.base_pose.yaw_radians]))[0],
        arm.base_pose.position_meters,
    )


def detect(image, board, lens=None):
    params = cv2.aruco.CharucoParameters()
    if lens is not None:
        params.cameraMatrix = np.asarray(lens["K"], dtype=float)
        params.distCoeffs = np.asarray(lens["D"], dtype=float)
    detector = cv2.aruco.CharucoDetector(board, params)
    corners, ids, _, _ = detector.detectBoard(image)
    if ids is None or len(ids) < MIN_CORNERS:
        raise ValueError(f"Need at least {MIN_CORNERS}/24 visible ChArUco corners")
    ids = ids.reshape(-1)
    if len(np.unique(ids)) != len(ids) or board.checkCharucoCornersCollinear(ids):
        raise ValueError("Ambiguous or collinear ChArUco corners")
    points = corners.reshape(-1, 2)
    if not np.isfinite(points).all():
        raise ValueError("Invalid detected corners")
    return ids, points


def object_points(board, ids):
    ids = np.asarray(ids)
    if ids.ndim != 1 or not np.issubdtype(ids.dtype, np.integer):
        raise ValueError("Corner IDs must be integers")
    if (
        len(ids) < MIN_CORNERS
        or len(set(ids.tolist())) != len(ids)
        or min(ids) < 0
        or max(ids) >= 24
    ):
        raise ValueError("Invalid ChArUco corner IDs")
    return board.getChessboardCorners()[ids].astype(np.float32)


def image_points(value, count):
    points = np.asarray(value, dtype=np.float32)
    if points.shape != (count, 2) or not np.isfinite(points).all():
        raise ValueError("Invalid image points")
    return points


def intrinsics_fit(views, board, image_size, max_rms=1.0):
    if len(views) < 12:
        raise ValueError(
            "Collect at least 12 varied intrinsic views; 20-30 recommended"
        )
    objects = [object_points(board, v["ids"]) for v in views]
    pixels = [image_points(v["corners"], len(o)) for v, o in zip(views, objects)]
    rms, k, d, rotations, translations = cv2.calibrateCamera(
        objects,
        pixels,
        tuple(image_size),
        None,
        None,
    )
    per_view = [
        float(
            np.sqrt(
                np.mean(
                    np.sum(
                        (cv2.projectPoints(o, r, t, k, d)[0].reshape(-1, 2) - p) ** 2,
                        axis=1,
                    )
                )
            )
        )
        for o, p, r, t in zip(objects, pixels, rotations, translations)
    ]
    if (
        not np.isfinite(k).all()
        or not np.isfinite(d).all()
        or min(k[0, 0], k[1, 1]) <= 0
    ):
        raise ValueError("Camera calibration returned invalid parameters")
    if not np.isfinite(rms) or rms > max_rms or max(per_view) > 2 * max_rms:
        raise ValueError(
            f"Intrinsic reprojection error too high: RMS {rms:.3f} px, worst view {max(per_view):.3f} px"
        )
    normals = np.array([cv2.Rodrigues(r)[0][:, 2] for r in rotations])
    tilt_span = float(
        np.degrees(np.arccos(np.clip((normals @ normals.T).min(), -1, 1)))
    )
    all_pixels = np.vstack(pixels)
    coverage = float(cv2.contourArea(cv2.convexHull(all_pixels)) / np.prod(image_size))
    if tilt_span < 15 or coverage < 0.15:
        raise ValueError(
            f"Insufficient intrinsic coverage: normal span {tilt_span:.1f} deg, image area {coverage:.1%}. Add tilted and edge views"
        )
    return dict(
        K=k.tolist(),
        D=d.reshape(-1).tolist(),
        image_size=list(image_size),
        rms_px=float(rms),
        per_view_rms_px=per_view,
        board_normal_span_deg=tilt_span,
        image_coverage_fraction=coverage,
    )


def estimate_board(view, board, lens, max_rms=1.5):
    objects = object_points(board, view["ids"])
    pixels = image_points(view["corners"], len(objects))
    k, d = np.asarray(lens["K"]), np.asarray(lens["D"])
    ok, r, t = cv2.solvePnP(objects, pixels, k, d, flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok:
        raise ValueError("Board pose estimation failed")
    r, t = cv2.solvePnPRefineLM(objects, pixels, k, d, r, t)
    pose = transform(cv2.Rodrigues(r)[0], t)
    depths = (objects @ pose[:3, :3].T + pose[:3, 3])[:, 2]
    projected = cv2.projectPoints(objects, r, t, k, d)[0].reshape(-1, 2)
    rms = float(np.sqrt(np.mean(np.sum((projected - pixels) ** 2, axis=1))))
    if min(depths) <= 0 or not np.isfinite(rms) or rms > max_rms:
        raise ValueError(f"Unreliable board pose: reprojection RMS {rms:.3f} px")
    return pose, rms


def rotation_degrees(rotation):
    return float(np.degrees(np.linalg.norm(cv2.Rodrigues(rotation)[0])))


def mean_pose(poses):
    u, _, vt = np.linalg.svd(sum(p[:3, :3] for p in poses))
    rotation = u @ np.diag([1.0, 1.0, np.linalg.det(u @ vt)]) @ vt
    return transform(rotation, np.mean([p[:3, 3] for p in poses], axis=0))


def consistency(poses, reference):
    distances = [float(np.linalg.norm(p[:3, 3] - reference[:3, 3])) for p in poses]
    angles = [rotation_degrees(reference[:3, :3].T @ p[:3, :3]) for p in poses]
    return dict(
        position_rms_mm=float(np.sqrt(np.mean(np.square(distances)))) * 1000,
        position_max_mm=max(distances) * 1000,
        rotation_rms_deg=float(np.sqrt(np.mean(np.square(angles)))),
        rotation_max_deg=max(angles),
        per_view_position_mm=[v * 1000 for v in distances],
        per_view_rotation_deg=angles,
    )


def handeye_fit(base_tools, camera_boards):
    if len(base_tools) < 12 or len(base_tools) != len(camera_boards):
        raise ValueError("Collect at least 12 paired hand-eye poses; 20-30 recommended")
    base_tools = [checked_transform(p) for p in base_tools]
    camera_boards = [checked_transform(p) for p in camera_boards]
    rotations = np.vstack(
        [
            cv2.Rodrigues(base_tools[0][:3, :3].T @ p[:3, :3])[0].reshape(3)
            for p in base_tools[1:]
        ]
    )
    singular = np.linalg.svd(rotations, compute_uv=False)
    if (
        singular[0] < np.deg2rad(15)
        or singular[1] < np.deg2rad(10)
        or singular[1] < singular[0] * 0.1
    ):
        raise ValueError(
            "Insufficient rotation diversity: rotate about at least two non-parallel axes"
        )
    r, t = cv2.calibrateHandEye(
        [p[:3, :3] for p in base_tools],
        [p[:3, 3] for p in base_tools],
        [p[:3, :3] for p in camera_boards],
        [p[:3, 3] for p in camera_boards],
        method=cv2.CALIB_HAND_EYE_PARK,
    )
    tool_camera = transform(r, t)
    if np.linalg.norm(tool_camera[:3, 3]) > 0.3:
        raise ValueError(
            "Camera mount offset exceeds 300 mm; check units and pose conventions"
        )
    base_boards = [g @ tool_camera @ c for g, c in zip(base_tools, camera_boards)]
    reference = mean_pose(base_boards)
    return (
        tool_camera,
        reference,
        consistency(base_boards, reference),
        singular.tolist(),
    )


def check_consistency(report, max_mm, max_deg):
    if report["position_max_mm"] > max_mm or report["rotation_max_deg"] > max_deg:
        raise ValueError(
            f"Board consistency failed: {report['position_max_mm']:.2f} mm / {report['rotation_max_deg']:.2f} deg; limits {max_mm} mm / {max_deg} deg"
        )


def manifest(session):
    value = read_json(session / "session.json")
    if value.get("schema_version") != 1 or value.get("environment") != "physical":
        raise ValueError("Expected a physical SO-101 calibration session")
    if set(board_spec()) != set(value["board"]):
        raise ValueError("Incomplete board definition")
    board_spec(value["board"])
    return value


def invalidate(session, stage):
    names = ["validation.json", "wrist-optics-fields.json", ".robot_calibration.json"]
    if stage != "validation":
        names.append("handeye.json")
    if stage == "intrinsics":
        names.append("intrinsics.json")
    for name in names:
        (session / name).unlink(missing_ok=True)


def load_views(session, stage, info):
    views = []
    for path in sorted((session / stage).glob("*.json")):
        view = read_json(path)
        if (
            view["camera"] != info["camera"]
            or view["image_size"] != info["image_size"]
            or view["board"] != info["board"]
        ):
            raise ValueError(f"Mixed camera, resolution or board in {path}")
        if stage != "intrinsics" and view["robot_identity"] != info.get(
            "robot_identity"
        ):
            raise ValueError(f"Mixed robot configurations in {path}")
        image_path = path.with_suffix(".jpg")
        if sha(image_path.read_bytes()) != view["image_sha256"]:
            raise ValueError(f"Capture image changed: {image_path}")
        view["sample_file"] = str(path.relative_to(session))
        views.append(view)
    return views


def lens_result(session, info):
    lens = read_json(session / "intrinsics.json")
    views = load_views(session, "intrinsics", info)
    # Robot identity may be bound after intrinsics were fitted.
    if {k: v for k, v in lens["session"].items() if k != "robot_identity"} != {
        k: v for k, v in info.items() if k != "robot_identity"
    }:
        raise ValueError("Intrinsics belong to a different session")
    if lens["sample_hashes"] != sample_hashes(views):
        raise ValueError("Intrinsic data changed; refit intrinsics")
    return lens


def sample_hashes(views):
    return {
        v["sample_file"]: sha(
            json.dumps(
                {k: x for k, x in v.items() if k != "sample_file"}, sort_keys=True
            ).encode()
        )
        for v in views
    }


def posed_views(session, stage, info, lens):
    board = make_board(info["board"])
    views = load_views(session, stage, info)
    base_tools, camera_boards, errors = [], [], []
    for view in views:
        # Re-detect using the fitted lens model rather than uncalibrated interpolation.
        image = cv2.imread(str(session / Path(view["sample_file"]).with_suffix(".jpg")))
        ids, corners = detect(image, board, lens)
        pose, error = estimate_board(dict(ids=ids, corners=corners), board, lens)
        base_tools.append(checked_transform(view["T_base_tool"]))
        camera_boards.append(pose)
        errors.append(error)
    return views, base_tools, camera_boards, errors


def initialize(args):
    if args.session.exists():
        raise ValueError(
            "Session directory already exists; resume capture or choose a new --session"
        )
    source = args.board if args.board is not None else DEFAULT_BOARD
    spec = board_spec(source, args.square_mm, args.marker_mm)
    write_json(
        args.session / "session.json",
        dict(
            schema_version=1,
            environment="physical",
            created_utc=now(),
            camera=args.camera,
            board=spec,
            image_size=None,
            robot_identity=None,
            frames=dict(
                tool="RUA tool (feedback quaternion xyzw)",
                base="SO-101 URDF root",
                camera="OpenCV optical: +X right, +Y down, +Z forward",
            ),
        ),
    )
    print(
        f"Initialized {args.session}\nBoard: {spec['squares_x']}x{spec['squares_y']}, {spec['dictionary']}; "
        f"{spec['square_length_m'] * 1000:g} mm squares, {spec['marker_length_m'] * 1000:g} mm markers\n"
        "Confirm printed dimensions with a ruler. Keep focus, resolution, and wrist mount unchanged throughout this session."
    )


def check_board(args):
    spec = board_spec(args.board or DEFAULT_BOARD, args.square_mm, args.marker_mm)
    board = make_board(spec)
    image = cv2.imread(str(args.image))
    if image is None:
        raise ValueError(f"Cannot read image: {args.image}")
    ids, corners = detect(image, board)
    cv2.aruco.drawDetectedCornersCharuco(
        image, corners.reshape(-1, 1, 2), ids.reshape(-1, 1)
    )
    args.output.parent.mkdir(parents=True, exist_ok=True)
    if not cv2.imwrite(str(args.output), image):
        raise OSError(f"Cannot save annotation: {args.output}")
    print(
        f"Pattern match: {spec['squares_x']}x{spec['squares_y']}, {spec['dictionary']}; "
        f"{len(ids)}/24 ChArUco corners\nAnnotated image: {args.output}\n"
        "Pattern check only: this does not verify millimetre dimensions or calibrate the camera."
    )


async def paired_capture(station, camera, robot, identity):
    from application.capture import arm_feedback, photo
    from application.contracts import JOINTS
    from control.sequence import compile_sequence
    from hebbian_rua.client.contract.station_api import ActionSequenceRequest

    async with asyncio.timeout(8):
        # Warm/flush a direct USB stream before bracketing the accepted image.
        if camera.startswith("usb:"):
            await photo(station, camera)
        before = arm_feedback(await station.state(), robot)
        await asyncio.sleep(0.15)
        jpeg, captured = await photo(station, camera)
        after = arm_feedback(await station.state(), robot)
        for arm in (before, after):
            velocities = np.asarray(arm.measured_joint_velocities)
            if (
                arm.mode == "moving"
                or velocities.shape != (5,)
                or not np.isfinite(velocities).all()
                or max(abs(velocities)) > 0.02
            ):
                raise ValueError(
                    "Arm must be settled, with joint speeds below 0.02 rad/s"
                )
        if (
            before.revision != after.revision
            or np.max(
                np.abs(np.asarray(before.measured_joints) - after.measured_joints)
            )
            > 0.003
        ):
            raise ValueError("Arm moved or its state changed during capture")
        before_time = int(before.sampled_unix_nano.root) / 1e9
        pose_time = int(after.sampled_unix_nano.root) / 1e9
        if (
            not before_time - MAX_SKEW_S <= captured <= pose_time + MAX_SKEW_S
            or abs(captured - pose_time) > MAX_SKEW_S
        ):
            raise ValueError("Frame and arm feedback differ by more than 120 ms")
        if not -0.1 <= time.time() - captured <= 0.5:
            raise ValueError("Stale camera frame")
        if not np.allclose(base_transform(before), base_transform(after), atol=1e-8):
            raise ValueError("Robot base placement changed during capture")
        probe = ActionSequenceRequest.model_validate(
            dict(
                steps=[
                    dict(
                        arms={
                            "arm": dict(
                                goal=dict(kind="joints", joints=after.measured_joints)
                            )
                        }
                    )
                ]
            )
        )
        compiled = await compile_sequence(
            station, probe
        )  # Compile only; never execute.
        identity = dict(
            identity,
            station_configuration=compiled.targets["arm"].configuration_identity,
        )
        world_base = base_transform(after)
        base_tool = np.linalg.inv(world_base) @ quaternion_pose(
            after.tool.position, after.tool.quaternion
        )
        return (
            jpeg,
            captured,
            dict(
                robot_identity=identity,
                joints_rad=after.measured_joints,
                joint_names=JOINTS,
                gripper_opening=after.gripper_opening,
                pose_captured_s=pose_time,
                frame_pose_skew_s=abs(captured - pose_time),
                T_base_tool=base_tool.tolist(),
                T_station_base=world_base.tolist(),
                tool_quaternion_xyzw=after.tool.quaternion,
            ),
        )


async def capture(args):
    from application.capture import photo
    from application.contracts import calibration
    from hebbian_rua import StationClient

    info = manifest(args.session)
    board = make_board(info["board"])
    robot, identity = None, None
    if args.stage != "intrinsics":
        serial, fingerprint = calibration()
        if not serial:
            raise ValueError(
                "Select this SO-101's saved RUA setup using SO101_SETUP_DIRECTORY/SO101_SERIAL"
            )
        robot = f"so101-{serial}"
        identity = dict(robot=robot, setup_calibration_sha256=fingerprint)
    print(
        "Read-only capture. Use your existing controller to position the arm, then stop.\nNever force powered joints by hand. Keep the board fixed for handeye/validation.\nEnter = capture; q = finish. Annotated frames are saved beside raw images."
    )
    saved = 0
    async with AsyncExitStack() as stack:
        station = None
        if robot or not info["camera"].startswith("usb:"):
            station = await stack.enter_async_context(
                StationClient(server=args.station, media_server=args.station)
            )
        while saved < args.count:
            # This process owns no motor bus or lease. A main-thread input also
            # lets Ctrl-C interrupt immediately without a blocked executor thread.
            response = input(f"[{args.stage} {saved + 1}/{args.count}] Ready? ")
            if response.strip().lower() == "q":
                break
            try:
                if robot:
                    jpeg, captured, extra = await paired_capture(
                        station, info["camera"], robot, identity
                    )
                else:
                    async with asyncio.timeout(8):
                        jpeg, captured = await photo(station, info["camera"])
                    extra = {}
                image = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
                if image is None:
                    raise ValueError("Camera returned an invalid image")
                # Keep rejected views inspectable without opening the USB camera
                # from a second process. This preview is not a calibration sample.
                (args.session / "latest-preview.jpg").write_bytes(jpeg)
                size = [image.shape[1], image.shape[0]]
                if info["image_size"] is not None and size != info["image_size"]:
                    raise ValueError(
                        "Resolution changed; start a separate calibration session"
                    )
                ids, corners = detect(image, board)
                if robot:
                    if (
                        info["robot_identity"] is not None
                        and info["robot_identity"] != extra["robot_identity"]
                    ):
                        raise ValueError(
                            "Robot setup or station configuration changed; start a new session"
                        )
                    existing = load_views(args.session, "handeye", info) + load_views(
                        args.session, "validation", info
                    )
                    if any(
                        np.max(
                            np.abs(np.asarray(v["joints_rad"]) - extra["joints_rad"])
                        )
                        < 0.035
                        for v in existing
                    ):
                        raise ValueError(
                            "Pose duplicates a saved sample; change the arm pose/orientation"
                        )
                directory = args.session / args.stage
                directory.mkdir(parents=True, exist_ok=True)
                number = (
                    max([int(p.stem) for p in directory.glob("*.json")], default=0) + 1
                )
                target = directory / f"{number:04d}"
                info["image_size"] = size
                if robot:
                    info["robot_identity"] = extra["robot_identity"]
                write_json(args.session / "session.json", info)
                invalidate(args.session, args.stage)
                target.with_suffix(".jpg").write_bytes(jpeg)
                write_json(
                    target.with_suffix(".json"),
                    dict(
                        schema_version=1,
                        camera=info["camera"],
                        image_size=size,
                        board=info["board"],
                        captured_s=captured,
                        image_sha256=sha(jpeg),
                        ids=ids.tolist(),
                        corners=corners.tolist(),
                        **extra,
                    ),
                )
                cv2.aruco.drawDetectedCornersCharuco(
                    image, corners.reshape(-1, 1, 2), ids.reshape(-1, 1)
                )
                if not cv2.imwrite(str(target) + ".annotated.jpg", image):
                    raise OSError("Cannot save annotated image")
                saved += 1
                print(
                    f"Saved {target.name}: {len(ids)}/24 corners, {size[0]}x{size[1]}"
                )
            except (ValueError, TimeoutError) as error:
                print(f"Rejected: {error}")
    print(f"Saved {saved} new {args.stage} captures in {args.session}")


def fit_intrinsics(args):
    invalidate(args.session, "intrinsics")
    info = manifest(args.session)
    views = load_views(args.session, "intrinsics", info)
    result = intrinsics_fit(
        views, make_board(info["board"]), info["image_size"], args.max_rms_px
    )
    write_json(
        args.session / "intrinsics.json",
        dict(
            schema_version=1,
            created_utc=now(),
            opencv_version=cv2.__version__,
            session=info,
            sample_hashes=sample_hashes(views),
            **result,
        ),
    )
    print(f"Intrinsic RMS: {result['rms_px']:.3f} px; saved intrinsics.json")


def solve(args):
    invalidate(args.session, "handeye")
    info = manifest(args.session)
    lens = lens_result(args.session, info)
    views, tools, boards, errors = posed_views(args.session, "handeye", info, lens)
    mount, reference, report, singular = handeye_fit(tools, boards)
    check_consistency(report, args.max_board_mm, args.max_board_deg)
    write_json(
        args.session / "handeye.json",
        dict(
            schema_version=1,
            created_utc=now(),
            session=info,
            method="PARK",
            intrinsics_sha256=sha((args.session / "intrinsics.json").read_bytes()),
            sample_hashes=sample_hashes(views),
            T_tool_camera=mount.tolist(),
            T_base_board=reference.tolist(),
            training=report,
            board_pose_rms_px=errors,
            rotation_excitation_singular_rad=singular,
            validated=False,
        ),
    )
    print(
        f"Training board error: {report['position_max_mm']:.2f} mm / {report['rotation_max_deg']:.2f} deg\nSaved handeye.json; collect independent validation poses next."
    )


def validate(args):
    invalidate(args.session, "validation")
    info = manifest(args.session)
    lens = lens_result(args.session, info)
    fit = read_json(args.session / "handeye.json")
    if fit["session"] != info or fit["intrinsics_sha256"] != sha(
        (args.session / "intrinsics.json").read_bytes()
    ):
        raise ValueError("Session/intrinsics changed; solve hand-eye again")
    training = load_views(args.session, "handeye", info)
    if fit["sample_hashes"] != sample_hashes(training):
        raise ValueError("Hand-eye samples changed; solve again")
    views, tools, boards, errors = posed_views(args.session, "validation", info, lens)
    if len(views) < 5:
        raise ValueError("Collect at least five independent validation poses")
    for view in views:
        if any(
            np.max(np.abs(np.asarray(t["joints_rad"]) - view["joints_rad"])) < 0.035
            for t in training
        ):
            raise ValueError("Validation pose duplicates a training pose")
    mount = checked_transform(fit["T_tool_camera"])
    # Compare against the TRAINING board reference; do not re-centre validation.
    report = consistency(
        [g @ mount @ c for g, c in zip(tools, boards)],
        checked_transform(fit["T_base_board"]),
    )
    accepted = (
        report["position_max_mm"] <= args.max_board_mm
        and report["rotation_max_deg"] <= args.max_board_deg
    )
    write_json(
        args.session / "validation.json",
        dict(
            schema_version=1,
            created_utc=now(),
            accepted=accepted,
            session=info,
            handeye_sha256=sha((args.session / "handeye.json").read_bytes()),
            sample_hashes=sample_hashes(views),
            report=report,
            board_pose_rms_px=errors,
            limits=dict(
                position_max_mm=args.max_board_mm, rotation_max_deg=args.max_board_deg
            ),
        ),
    )
    check_consistency(report, args.max_board_mm, args.max_board_deg)
    k = np.asarray(lens["K"])
    fields = dict(
        image_size=lens["image_size"],
        focal_px=[k[0, 0], k[1, 1]],
        principal_px=[k[0, 2], k[1, 2]],
        distortion=lens["D"],
        camera_in_tool_m=mount[:3, 3].tolist(),
        camera_to_tool_rotvec=cv2.Rodrigues(mount[:3, :3])[0].reshape(-1).tolist(),
    )
    write_json(args.session / "wrist-optics-fields.json", fields)
    # Use the workspace-calibration skill's persistence helpers, keeping this
    # real-robot cache inside its own session rather than touching a sim cache.
    helper = (
        ROOT
        / "vendor/robotics-antigravity-plugin/plugins/robotics/skills/workspace-calibration/scripts/calibration.py"
    )
    module_spec = importlib.util.spec_from_file_location(
        "workspace_calibration", helper
    )
    if module_spec is None or module_spec.loader is None:
        raise ValueError("Workspace calibration helper is unavailable")
    module = importlib.util.module_from_spec(module_spec)
    module_spec.loader.exec_module(module)
    cache_path = args.session / ".robot_calibration.json"
    cache = module.load_calibration(cache_path)
    cache.update(
        dict(
            environment="physical",
            robot_identity=info["robot_identity"],
            camera=info["camera"],
            board=info["board"],
            K=lens["K"],
            D=lens["D"],
            image_size=lens["image_size"],
            T_ee_cam=fit["T_tool_camera"],
            T_base_board=fit["T_base_board"],
            frames=info["frames"],
            validation=read_json(args.session / "validation.json"),
        )
    )
    module.save_calibration(cache_path, cache)
    print(
        f"Validation PASS: max {report['position_max_mm']:.2f} mm / {report['rotation_max_deg']:.2f} deg\nSaved wrist-optics-fields.json and .robot_calibration.json\nOptics fields need surveyed scene markers before use in a full workspace survey."
    )


def positive(value):
    result = float(value)
    if not np.isfinite(result) or result <= 0:
        raise argparse.ArgumentTypeError("Expected a positive finite number")
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    init = commands.add_parser(
        "init", help="Create a session (default: photographed 7x5 / 6x6 board)"
    )
    init.add_argument(
        "--camera", default="wrist", help="RUA camera name or usb:<video index>"
    )
    init.add_argument("--board", type=Path, help="Generated board parameter JSON")
    init.add_argument(
        "--square-mm",
        type=positive,
        help="Actual measured square length; scales marker length proportionally",
    )
    init.add_argument(
        "--marker-mm", type=positive, help="Override actual measured marker length"
    )
    check = commands.add_parser(
        "check-board",
        help="Verify board layout against a saved photo without collecting calibration data",
    )
    check.add_argument("image", type=Path)
    check.add_argument(
        "--board",
        type=Path,
        help="Board parameter JSON; defaults to the photographed board",
    )
    check.add_argument("--square-mm", type=positive)
    check.add_argument("--marker-mm", type=positive)
    check.add_argument(
        "--output", type=Path, default=ROOT / "hardware/local/board-check.jpg"
    )
    collect = commands.add_parser(
        "capture", help="Read images and, for handeye/validation, paired RUA feedback"
    )
    collect.add_argument("stage", choices=STAGES)
    collect.add_argument("--count", type=int, default=25)
    collect.add_argument("--station", default="http://127.0.0.1:8792")
    intrinsic = commands.add_parser(
        "intrinsics", help="Fit pinhole K and five distortion coefficients"
    )
    intrinsic.add_argument("--max-rms-px", type=positive, default=1.0)
    solve_cmd = commands.add_parser("solve", help="Fit camera-to-tool extrinsics")
    validation = commands.add_parser(
        "validate", help="Test held-out poses and export accepted calibration"
    )
    for command in (init, collect, intrinsic, solve_cmd, validation):
        command.add_argument("--session", type=Path, default=DEFAULT_SESSION)
    for command in (solve_cmd, validation):
        command.add_argument("--max-board-mm", type=positive, default=5.0)
        command.add_argument("--max-board-deg", type=positive, default=2.0)
    args = parser.parse_args(argv)
    if args.command == "capture" and args.count <= 0:
        parser.error("--count must be positive")
    try:
        if args.command == "capture":
            asyncio.run(capture(args))
        else:
            {
                "init": initialize,
                "check-board": check_board,
                "intrinsics": fit_intrinsics,
                "solve": solve,
                "validate": validate,
            }[args.command](args)
    except (ValueError, OSError, TimeoutError, cv2.error) as error:
        print(f"Calibration error: {error}", file=sys.stderr)
        return 1
    except (KeyboardInterrupt, EOFError):
        print("Capture stopped; saved samples are retained.")
        return 130
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
