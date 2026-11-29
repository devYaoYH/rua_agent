"""Inspect a completed rehearsal locally, preflight hardware, or execute under a lease."""

import argparse
import asyncio
import json
import time
from pathlib import Path

import numpy as np
from hebbian_rua import StationClient
from hebbian_rua.client.contract.station_api import (
    ActionSequenceCompleted,
    ActionSequenceJointsMovement,
    ActionSequenceMove,
    ActionSequenceRequest,
)

from application.capture import HARDWARE, arm_feedback, photo
from application.contracts import (
    Capture,
    POSE_FRAME_SKEW_S,
    JAW_FRACTION,
    MAX_AGE_S,
    PATH_RAD,
    Reconstruction,
    Route,
    SPEED,
    START_RAD,
    Survey,
    TOOL_M,
    calibrated_config,
    calibration,
    digest,
    drift_bounds,
    save,
    verified_scene,
)
from control.sequence import compile_sequence
from hardware.recording import audit, record as record_frame
from hardware.vision import check_markers, check_waypoint_pixels, image_change


def load_bundle(directory, *, include_waypoints=False):
    manifest = json.loads((directory / "submission.json").read_bytes())
    if manifest.get("bounds") != drift_bounds():
        raise ValueError(
            "Rehearsal drift bounds differ from the local execution policy"
        )
    files = {
        "request.txt",
        "photo.jpg",
        "capture.json",
        "scene.json",
        "route.json",
        "sequence.json",
        "trace.json",
        "trajectory.gif",
    }
    if "survey.json" in manifest["files"]:
        files.add("survey.json")
    if manifest["version"] == 2:
        files.update(
            {
                "waypoints.json",
                "trajectory.mp4",
                "scene.mjb",
                "scene.jpg",
                "review.html",
            }
        )
        files.update(
            set(manifest["files"]).intersection(
                {"overview.jpg", "stereo.json", "replan-context.json"}
            )
        )
    if manifest["version"] not in (1, 2) or set(manifest["files"]) != files:
        raise ValueError("Incomplete submission")
    blobs = {name: (directory / name).read_bytes() for name in files}
    if any(digest(data) != manifest["files"][name] for name, data in blobs.items()):
        raise ValueError("Rehearsal contents have changed")
    capture = Capture.model_validate_json(blobs["capture.json"])
    route = Route.model_validate_json(blobs["route.json"])
    scene = Reconstruction.model_validate_json(blobs["scene.json"])
    survey = (
        Survey.model_validate_json(blobs["survey.json"])
        if "survey.json" in files
        else None
    )
    source = ActionSequenceRequest.model_validate_json(blobs["sequence.json"])
    records = json.loads(blobs["trace.json"])
    if (
        not route.reachable
        or source.expected_revisions
        or len(route.targets_m) != len(source.steps)
    ):
        raise ValueError("Sequence does not match accepted route")
    paths = []
    last = np.asarray(capture.joints)
    for target, step, rows in zip(route.targets_m, source.steps, records, strict=True):
        if list(step.arms) != ["arm"]:
            raise ValueError("Unknown arm in source")
        move = step.arms["arm"]
        if not (
            isinstance(move, ActionSequenceMove)
            and isinstance(move.goal, ActionSequenceJointsMovement)
            and move.max_joint_speed == SPEED
            and move.at_seconds
            and 0 < move.at_seconds < 60
            and move.goal.max_joint_speed is None
            and not move.waypoints
            and move.gripper_opening is None
            and move.max_joint_acceleration is None
            and move.max_joint_jerk is None
        ):
            raise ValueError("Expected the rehearsed bounded five-joint move")
        samples = np.array(
            [[row["t"], *row["q"], *row["xyz"]] for row in rows], dtype=float
        )
        goal = np.array(move.goal.joints)
        if (
            len(samples) < 2
            or samples.shape[1] != 9
            or not np.isfinite(samples).all()
            or goal.shape != (5,)
            or not np.isfinite(goal).all()
            or samples[0, 0] != 0
            or np.any(np.diff(samples[:, 0]) <= 0)
            or np.max(abs(samples[0, 1:6] - last)) > 0.001
            or np.max(abs(samples[-1, 1:6] - goal)) > 0.04
            or np.linalg.norm(samples[-1, 6:] - target) > TOOL_M
        ):
            raise ValueError("Invalid or discontinuous simulated trajectory")
        paths.append(samples)
        last = samples[-1, 1:6]
    waypoints = (
        json.loads(blobs["waypoints.json"]) if "waypoints.json" in blobs else None
    )
    if waypoints is not None:
        if waypoints["bounds"] != drift_bounds() or len(waypoints["frames"]) < 2:
            raise ValueError("Invalid visual waypoint reference")
        for i, (checkpoint, path, target) in enumerate(
            zip(waypoints["checkpoints"], paths, route.targets_m, strict=True), 1
        ):
            if (
                checkpoint["move"] != i
                or not np.allclose(checkpoint["q_rad"], path[-1, 1:6])
                or not np.allclose(checkpoint["target_m"], target)
                or not np.allclose(checkpoint["tool_m"], path[-1, 6:])
            ):
                raise ValueError("Waypoint differs from its simulated endpoint")
    bundle = capture, scene, survey, source, paths, blobs["photo.jpg"]
    return (*bundle, waypoints) if include_waypoints else bundle


def eligible(capture, scene, survey):
    if capture.source != "station" or not capture.station_configuration:
        raise ValueError(
            "Physical execution requires a capture from this physical station"
        )
    serial, fingerprint = calibration()
    if (
        capture.robot != f"so101-{serial}"
        or fingerprint != capture.calibration_sha256
        or digest(calibrated_config().read_bytes()) != capture.config_sha256
    ):
        raise ValueError("Robot or calibration changed since rehearsal")
    if not 0 <= time.time() - capture.captured_s <= MAX_AGE_S:
        raise ValueError("Rehearsal capture expired")
    if not verified_scene(scene, survey) or survey.camera != capture.camera:
        raise ValueError("Scene does not match the measured camera/workspace survey")


def near(arm, q, xyz, tolerance):
    if np.max(np.abs(np.asarray(arm.measured_joints) - q)) > tolerance:
        raise ValueError("Joint drift from rehearsed position")
    if np.linalg.norm(np.asarray(arm.tool.position) - xyz) > TOOL_M:
        raise ValueError("Tool drift from rehearsed position")


def on_path(arm, samples, cursor, elapsed):
    # Allow differences in RUA's time parameterization while preserving forward order.
    window = samples[cursor:]
    window = window[window[:, 0] <= samples[cursor, 0] + max(0.2, elapsed * 3)]
    joint_err = np.max(np.abs(window[:, 1:6] - arm.measured_joints), axis=1)
    tool_err = np.linalg.norm(window[:, 6:] - arm.tool.position, axis=1)
    distances = np.maximum(joint_err / PATH_RAD, tool_err / TOOL_M)
    match = int(np.argmin(distances))
    if distances[match] > 1:
        raise ValueError(
            f"Outside path corridor at reference time {window[match, 0]:.2f} s: "
            f"joint error {joint_err[match]:.4f} rad (limit {PATH_RAD}), "
            f"tool error {tool_err[match]:.4f} m (limit {TOOL_M})"
        )
    return cursor + match


async def feedback(station, capture, revision=None):
    async with asyncio.timeout(0.5):
        arm = arm_feedback(await station.state(), capture.robot)
    if revision is not None and arm.revision != revision:
        raise ValueError("RUA arm revision changed")
    if (
        arm.mode not in ("holding", "moving")
        or abs(arm.gripper_opening - capture.jaw) > JAW_FRACTION
    ):
        raise ValueError("Arm mode or jaw opening diverged")
    if (
        len(arm.measured_joint_velocities) != 5
        or not np.isfinite(arm.measured_joint_velocities).all()
    ):
        raise ValueError("Missing joint velocity feedback")
    if max(abs(v) for v in arm.measured_joint_velocities) > SPEED + 0.12:
        raise ValueError("Measured joint speed exceeded the rehearsal envelope")
    return arm


async def visual(
    station,
    capture,
    survey,
    baseline,
    *,
    initial=False,
    recording=None,
    planned_check=None,
):
    async with asyncio.timeout(6 if initial else 1):
        jpg, stamp = await photo(station, capture.camera)
        if recording or survey.mount == "wrist":
            arm = await feedback(station, capture)
        if recording:
            record_frame(*recording, stamp, arm, jpg)
        if time.time() - stamp > 0.5:
            raise ValueError("Stale camera frame")
        if survey.mount == "wrist":
            if abs(int(arm.sampled_unix_nano.root) / 1e9 - stamp) > POSE_FRAME_SKEW_S:
                raise ValueError("Wrist pose and frame timestamps differ")
            corners = check_markers(jpg, arm, survey.wrist)
            if planned_check:
                planned_check(arm, stamp, corners)
        else:
            image_change(baseline, jpg, survey.watch_roi)
        if initial:
            image_change(baseline, jpg, (0, 0, 1, 1))
    return stamp


class ReplanRequired(RuntimeError):
    """A fresh eligible replan request has been written."""


class StopUnconfirmed(RuntimeError):
    pass


async def watched_move(
    station,
    lease,
    compilation,
    capture,
    survey,
    baseline,
    path,
    revision,
    recording=None,
    reference=None,
):
    visual_cursor, last_time = 0, None

    def planned_check(arm, stamp, corners):
        nonlocal visual_cursor, last_time
        frames, times, start = reference
        visual_cursor = on_path(
            arm, path, visual_cursor, 0.5 if last_time is None else stamp - last_time
        )
        last_time = stamp
        check_waypoint_pixels(
            corners, survey.wrist, frames, times, start + path[visual_cursor, 0]
        )

    async def watch_vision():
        previous = 0.0
        while True:
            stamp = await visual(
                station,
                capture,
                survey,
                baseline,
                recording=recording,
                planned_check=planned_check if reference else None,
            )
            if stamp <= previous:
                raise ValueError("Frozen camera stream")
            previous = stamp
            await asyncio.sleep(0.15)

    vision = asyncio.create_task(watch_vision())
    try:
        async with asyncio.timeout(2 * path[-1, 0] + 4):
            async with asyncio.timeout(1):
                handle = await lease.start_compiled_execution(
                    compilation, expected_revisions={"arm": revision}
                )
            cursor, previous = 0, time.monotonic()
            while True:
                if vision.done():
                    vision.result()
                arm = await feedback(station, capture, revision)
                now = time.monotonic()
                cursor = on_path(arm, path, cursor, now - previous)
                previous = now
                async with asyncio.timeout(0.5):
                    record = await handle.status()
                if record.phase.state != "running":
                    if not isinstance(record.phase, ActionSequenceCompleted):
                        raise ValueError(f"RUA stopped: {record.phase}")
                    near(arm, path[-1, 1:6], path[-1, 6:], START_RAD)
                    await visual(
                        station,
                        capture,
                        survey,
                        baseline,
                        planned_check=planned_check if reference else None,
                    )
                    if vision.done():
                        vision.result()
                    return record
                await asyncio.sleep(0.03)
    except BaseException:
        # Also covers Ctrl-C, indeterminate submission and telemetry timeouts.
        try:
            async with asyncio.timeout(2):
                result = await station.arm("arm").stop()
                if not result.completed:
                    raise RuntimeError(result.detail)
        except BaseException as stop_error:
            raise StopUnconfirmed(
                f"Could not confirm RUA stop: {stop_error}"
            ) from stop_error
        raise
    finally:
        vision.cancel()
        await asyncio.gather(vision, return_exceptions=True)


async def dispatch(directory, mode, bundle):
    capture, scene, survey, source, paths, baseline, waypoints = bundle
    if mode == "audit":
        report = audit(directory, survey, paths, baseline, waypoints)
        save(directory / "drift-report.json", report)
        print(json.dumps(report))
        if report["violations"]:
            raise ValueError("Offline audit detected drift")
        return
    if mode == "inspect":
        print(
            f"Verified {len(paths)} simulated moves; source={capture.source}; "
            f"matched survey={verified_scene(scene, survey)}"
        )
        return
    eligible(capture, scene, survey)
    frames = waypoints["frames"] if waypoints and survey.mount == "wrist" else []
    times = [f["time_s"] for f in frames]
    starts = np.cumsum([0.0] + [p[-1, 0] for p in paths])
    async with StationClient(server=HARDWARE, media_server=HARDWARE) as station:
        async with asyncio.timeout(5):
            compiled = await compile_sequence(station, source)
        if (
            compiled.targets["arm"].configuration_identity
            != capture.station_configuration
        ):
            raise ValueError("Physical controller configuration changed")

        async def preflight():
            arm = await feedback(station, capture)
            if arm.mode != "holding":
                raise ValueError(
                    "Expected a stationary arm holding the rehearsed start"
                )
            near(arm, capture.joints, capture.tool_m, START_RAD)
            await visual(station, capture, survey, baseline, initial=True)
            return arm.revision

        await preflight()
        if mode == "preflight":
            print("Physical preflight passed")
            return
        # A submitted episode is single-use, including interrupted/uncertain executions.
        async with station.holding_lease("supervised rehearsed trajectory") as lease:
            revision = await preflight()
            with (directory / "execution-started.json").open("x") as marker:
                json.dump(
                    {"time": time.time(), "compilation": compiled.compilation_id},
                    marker,
                )
            try:
                for index, (step, path) in enumerate(
                    zip(source.steps, paths, strict=True)
                ):
                    eligible(capture, scene, survey)
                    program = await compile_sequence(
                        station, ActionSequenceRequest(steps=[step])
                    )
                    if (
                        program.targets["arm"].configuration_identity
                        != capture.station_configuration
                    ):
                        raise ValueError("Configuration changed between steps")
                    await visual(station, capture, survey, baseline)
                    arm = await feedback(station, capture, revision)
                    near(arm, path[0, 1:6], path[0, 6:], START_RAD)
                    record = await watched_move(
                        station,
                        lease,
                        program.compilation_id,
                        capture,
                        survey,
                        baseline,
                        path,
                        revision,
                        recording=(directory, index + 1),
                        reference=(frames, times, starts[index]) if frames else None,
                    )
                    (directory / f"hardware-step-{index + 1}.json").write_text(
                        record.model_dump_json(indent=2)
                    )
            except BaseException as exc:
                (directory / "hardware-interruption.json").write_text(
                    json.dumps(
                        {
                            "time": time.time(),
                            "step": index + 1,
                            "cause": type(exc).__name__,
                            "detail": str(exc),
                        },
                        indent=2,
                    )
                )
                raise
        print("Physical trajectory completed")


async def run(directory, mode):
    bundle = load_bundle(directory, include_waypoints=True)
    if (
        mode in ("execute", "preflight")
        and (directory / "execution-started.json").exists()
    ):
        raise FileExistsError("This trajectory has already been submitted")
    try:
        return await dispatch(directory, mode, bundle)
    except (FileExistsError, asyncio.CancelledError):
        raise
    except Exception as exc:
        capture = bundle[0]
        if mode in ("execute", "preflight") and capture.source == "station":
            prior = directory / "hardware-interruption.json"
            detail = json.loads(prior.read_text()) if prior.exists() else {}
            request = {
                "stage": mode,
                "cause": type(exc).__name__,
                "detail": str(exc),
                "ready_for_planning": not isinstance(exc, StopUnconfirmed),
                "step": detail.get("step"),
                "time": time.time(),
                "completed_moves": [
                    i
                    for i in range(1, len(bundle[4]) + 1)
                    if (directory / f"hardware-step-{i}.json").exists()
                ],
            }
            # An unconfirmed stop must survive subsequent failed preflights.
            path = directory / "replan-request.json"
            if path.exists() and not json.loads(path.read_bytes()).get(
                "ready_for_planning"
            ):
                request["ready_for_planning"] = False
            save(path, request)
            print(f"Replanning request: {path}", flush=True)
            if request["ready_for_planning"]:
                raise ReplanRequired(str(exc)) from exc
        raise


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=["inspect", "audit", "preflight", "execute"])
    parser.add_argument("episode", type=Path)
    parser.add_argument(
        "--replan-on-drift",
        action="store_true",
        help="After stopping, recapture and simulate a new review package",
    )
    args = parser.parse_args()
    if args.replan_on_drift and args.mode != "execute":
        parser.error("--replan-on-drift requires execute")
    try:
        asyncio.run(run(args.episode, args.mode))
    except Exception as exc:
        if args.replan_on_drift and isinstance(exc, ReplanRequired):
            path = args.episode / "replan-request.json"
            if path.is_file() and json.loads(path.read_bytes()).get(
                "ready_for_planning"
            ):
                from application.workflow import configure_replan, episode

                plan = argparse.Namespace(
                    fixture=False, offline=False, scene_photo=None, reuse_scene=None
                )
                configure_replan(plan, args.episode)
                episode(plan)
                print("Replacement rehearsal awaits review. Physical execution ended.")
        raise SystemExit(f"{args.mode} stopped: {exc}") from None


if __name__ == "__main__":
    main()
