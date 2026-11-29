"""Collect paired wrist calibration views using a prepared RUA joint-space plan.

The plan supplies a supported park, a clearance transit, a viewing centre and
bounded targets. RUA owns the motor bus and retains its native motion guards.
"""

import argparse
import asyncio
from pathlib import Path
import signal
import time

import cv2
from hebbian_rua import StationClient
import numpy as np

from application.contracts import calibration
from hardware.calibrate_wrist import (
    DEFAULT_SESSION,
    detect,
    estimate_board,
    invalidate,
    lens_result,
    load_views,
    make_board,
    manifest,
    now,
    paired_capture,
    read_json,
    sha,
    write_json,
)


def save_sample(session, stage, info, lens, jpeg, captured, extra):
    image = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
    if image is None or [image.shape[1], image.shape[0]] != info["image_size"]:
        raise ValueError("Camera image/resolution mismatch")
    (session / "latest-preview.jpg").write_bytes(jpeg)
    board = make_board(info["board"])
    ids, corners = detect(image, board, lens)
    _, error = estimate_board(dict(ids=ids, corners=corners), board, lens)
    identity = extra["robot_identity"]
    if info["robot_identity"] is not None and info["robot_identity"] != identity:
        raise ValueError("Robot configuration changed")
    if info["robot_identity"] is None:
        info["robot_identity"] = identity
        write_json(session / "session.json", info)
    existing = load_views(session, "handeye", info) + load_views(
        session, "validation", info
    )
    if any(
        np.max(np.abs(np.asarray(v["joints_rad"]) - extra["joints_rad"])) < 0.035
        for v in existing
    ):
        raise ValueError("Duplicate calibration pose")
    directory = session / stage
    directory.mkdir(exist_ok=True)
    number = max([int(p.stem) for p in directory.glob("*.json")], default=0) + 1
    target = directory / f"{number:04d}"
    invalidate(session, stage)
    target.with_suffix(".jpg").write_bytes(jpeg)
    write_json(
        target.with_suffix(".json"),
        dict(
            schema_version=1,
            camera=info["camera"],
            image_size=info["image_size"],
            board=info["board"],
            captured_s=captured,
            image_sha256=sha(jpeg),
            ids=ids.tolist(),
            corners=corners.tolist(),
            board_pose_rms_px=error,
            **extra,
        ),
    )
    cv2.aruco.drawDetectedCornersCharuco(
        image, corners.reshape(-1, 1, 2), ids.reshape(-1, 1)
    )
    cv2.imwrite(str(target) + ".annotated.jpg", image)
    return dict(sample=str(target.relative_to(session)), corners=len(ids), rms_px=error)


async def run(args):
    plan = read_json(args.plan)
    session = args.session
    info = manifest(session)
    lens = lens_result(session, info)
    serial, fingerprint = calibration()
    identity = dict(robot=f"so101-{serial}", setup_calibration_sha256=fingerprint)
    park, transit, centre = [
        np.asarray(plan[k], dtype=float) for k in ("park", "transit", "centre")
    ]
    targets = plan[args.stage]
    if not serial or not targets:
        raise ValueError("Missing robot setup or pose plan")
    report = dict(started_utc=now(), stage=args.stage, events=[], saved=0, errors=[])
    report_path = session / f"auto-{args.stage}-report.json"
    aborted = asyncio.Event()
    loop = asyncio.get_running_loop()
    for sig in (signal.SIGINT, signal.SIGTERM):
        loop.add_signal_handler(sig, aborted.set)
    enabled = False
    async with StationClient(server=args.station, media_server=args.station) as station:
        async with station.holding_lease(f"ChArUco {args.stage}") as lease:
            arm = station.arm("arm")
            moving = lease.arm("arm")

            async def move(q):
                a = await arm.state()
                result = await moving.move_to_joints(
                    np.asarray(q).tolist(),
                    max_joint_speed=0.15,
                    max_joint_acceleration=0.25,
                    max_joint_jerk=0.8,
                    expected_revision=a.revision,
                )
                if not result.completed or result.was_limited:
                    raise RuntimeError(f"RUA move stopped/refused: {result.detail}")

            current = await station.state()
            a = current.arms[0]
            if (
                current.robot != identity["robot"]
                or a.mode != "disabled"
                or a.fault
                or a.interlocks
                or a.active_trip
            ):
                raise RuntimeError(
                    "Expected this robot, disabled without a fault/interlock"
                )
            if np.max(np.abs(np.asarray(a.measured_joints) - park)) > 0.035:
                raise RuntimeError("Arm is away from the supported plan start")
            if abs(a.gripper_opening - plan["jaw_fraction"]) > 0.03:
                raise RuntimeError("Gripper differs from prepared plan")
            try:
                result = await arm.enable(expected_revision=a.revision)
                if not result.completed:
                    raise RuntimeError(f"Enable refused: {result.detail}")
                enabled = True
                await move(transit)
                await move(centre)
                consecutive_failures = 0
                started = time.monotonic()
                for index, q in enumerate(targets, 1):
                    if aborted.is_set() or time.monotonic() - started > 280:
                        raise RuntimeError(
                            "Capture interrupted or exceeded time budget"
                        )
                    await move(q)
                    await asyncio.sleep(0.7)
                    try:
                        jpeg, stamp, extra = await paired_capture(
                            station, info["camera"], identity["robot"], identity
                        )
                        saved = save_sample(
                            session, args.stage, info, lens, jpeg, stamp, extra
                        )
                        report["saved"] += 1
                        consecutive_failures = 0
                        event = dict(target=index, **saved)
                        print(
                            f"{args.stage} {index}/{len(targets)}: saved {saved['sample']}; {saved['corners']} corners; {saved['rms_px']:.3f} px",
                            flush=True,
                        )
                    except (ValueError, TimeoutError) as error:
                        event = dict(target=index, rejected=str(error))
                        report["errors"].append(event)
                        consecutive_failures += 1
                        print(f"{args.stage} {index}: rejected: {error}", flush=True)
                    report["events"].append(event)
                    write_json(report_path, report)
                    await move(centre)
                    if consecutive_failures >= 3:
                        raise RuntimeError(
                            "Three consecutive unusable views; returning to rest"
                        )
            except BaseException as error:
                report["errors"].append(dict(error=f"{type(error).__name__}: {error}"))
                print(f"Ending capture: {error}", flush=True)
            finally:
                if enabled:
                    try:
                        await arm.stop()
                        await move(centre)
                        await move(transit)
                        await move(park)
                        await asyncio.sleep(0.4)
                        a = await arm.state()
                        if (
                            np.max(np.abs(np.asarray(a.measured_joints) - park)) > 0.035
                            or a.tool.position[2] > 0.035
                        ):
                            raise RuntimeError(
                                "Park position was not reached; torque left on"
                            )
                        result = await arm.disable(expected_revision=a.revision)
                        if not result.completed:
                            raise RuntimeError(f"Disable refused: {result.detail}")
                        a = await arm.state()
                        report["parked_and_disabled"] = a.mode == "disabled"
                        report["final_state"] = a.model_dump(mode="json")
                    except BaseException as error:
                        report["parked_and_disabled"] = False
                        report["errors"].append(
                            dict(cleanup=f"{type(error).__name__}: {error}")
                        )
                        await arm.stop()
                report["finished_utc"] = now()
                write_json(report_path, report)
                print(
                    f"Saved {report['saved']} {args.stage} views; parked/disabled: {report.get('parked_and_disabled', False)}",
                    flush=True,
                )
    return (
        0
        if report.get("parked_and_disabled")
        and report["saved"] >= (12 if args.stage == "handeye" else 5)
        else 1
    )


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("stage", choices=["handeye", "validation"])
    p.add_argument("--plan", type=Path, required=True)
    p.add_argument("--session", type=Path, default=DEFAULT_SESSION)
    p.add_argument("--station", default="http://127.0.0.1:8792")
    args = p.parse_args()
    return asyncio.run(run(args))


if __name__ == "__main__":
    raise SystemExit(main())
