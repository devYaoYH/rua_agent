"""Local robotics operations. The caller supplies scene and route decisions."""

import asyncio
import base64
import json
import shutil
import tempfile
import time
from pathlib import Path

from application.contracts import (
    ROOT,
    Capture,
    Reconstruction,
    Route,
    calibrated_config,
    digest,
    drift_bounds,
    save,
    verified_scene,
)

RUNS = ROOT / "runs"
SCENE_PHOTO_FILES = {
    "photo.jpg",
    "camera.json",
    "original.jpg",
    "original.png",
    "original.webp",
}
CAPTURE_FILES = {
    "wrist-calibration.json",
    "photo.jpg",
    "overview.jpg",
    "capture.json",
    "fixture-scene.json",
    "mock-scene.mjb",
    "assets.json",
    "scene-context.jpg",
    "scene-context.json",
    "modelling.json",
    "reconstructed-scene.json",
}
ENVIRONMENT_FILES = CAPTURE_FILES | {
    "scene.json",
    "scene.mjb",
    "scene.jpg",
    "survey.json",
    "stereo.json",
}
SUBMISSION_FILES = {
    "request.txt",
    "photo.jpg",
    "capture.json",
    "scene.json",
    "route.json",
    "sequence.json",
    "trace.json",
    "trajectory.gif",
    "waypoints.json",
    "trajectory.mp4",
    "scene.mjb",
    "scene.jpg",
    "review.html",
}


def episode_path(episode_id):
    path = (RUNS / episode_id).resolve()
    if path.parent != RUNS.resolve() or not path.is_dir():
        raise ValueError("Episode must be an existing direct child of runs/")
    return path


def new_episode(stage):
    RUNS.mkdir(exist_ok=True)
    return Path(tempfile.mkdtemp(prefix=f"tools-{stage}-", dir=RUNS))


def describe(path):
    return {
        "episode_id": path.name,
        "directory": str(path),
        "files": {p.name: str(p) for p in sorted(path.iterdir()) if p.is_file()},
    }


def seal(path, manifest, names):
    save(
        path / manifest,
        {
            "version": 1,
            "files": {
                name: digest((path / name).read_bytes())
                for name in sorted(names)
                if (path / name).is_file()
            },
        },
    )


def verified_files(path, manifest, allowed, required):
    path = path.resolve()
    value = json.loads((path / manifest).read_bytes())
    names = set(value["files"])
    if value["version"] != 1 or not required <= names <= allowed:
        raise ValueError("Invalid episode manifest")
    for name in names:
        if (path / name).resolve().parent != path or digest(
            (path / name).read_bytes()
        ) != value["files"][name]:
            raise ValueError(f"Episode file changed: {name}")
    return names


def copy_files(source, destination, names):
    for name in names:
        shutil.copyfile(source / name, destination / name)


def skills():
    return {
        p.parent.name: p.parent for p in (ROOT / ".agents/skills").glob("*/SKILL.md")
    }


async def robotics_capabilities(params):
    from robotics_tools.catalog import definitions
    from application.contracts import Survey

    return {
        "version": 1,
        "workflow": [
            "capture",
            "adb_camera_photo (optional exocentric context)",
            "robotics_reconstruct (hosted Antigravity) or agent supplies scene",
            "build_environment",
            "agent supplies route",
            "simulate",
            "inspect",
            "preflight",
            "execute",
        ],
        "scope": "Free-space positional reaches with fixed jaw opening. The mock source additionally supports a staged scoop pickup with an explicit MuJoCo grasp constraint through robotics_plan_pickup.",
        "capture_sources": ["fixture", "mock", "physical"],
        "orchestration": {
            "calibrated_control": [
                "robotics_calibration",
                "robotics_joint_state",
                "robotics_jog_joint",
                "robotics_wrist_move",
            ],
            "exocentric_capture": ["adb_devices", "adb_camera_photo"],
            "hosted_modelling": "robotics_reconstruct: conservative box/open-tray geometry with explicit uncertainty",
            "so101_simulation": [
                "robotics_build_environment",
                "robotics_simulate",
                "robotics_inspect",
            ],
            "execution": ["robotics_preflight", "robotics_execute", "robotics_stop"],
            "escalation": "Failed physical preflight/execution returns ok=false plus escalation with original goal, absolute targets, completed moves and recovery/operator requirements. Never retry a used submission.",
            "adb_monitoring": "ADB scene photos are supplementary unsynchronized context; physical execution retains calibrated wrist/scene monitoring and survey checks.",
        },
        "wrist_calibration": "robotics_calibration(target='hardware') loads the accepted local profile. Hardware wrist images and physical captures use its camera source and resolution; captures save wrist-calibration.json. Simulation uses its own model. Surveyed scene landmarks are still required for physical trajectory monitoring.",
        "units": {
            "position": "metres in robot base frame, +X forward, +Y left, +Z up",
            "joints": "radians",
            "jaw": "0 closed to 1 open",
        },
        "direct_control": {
            "channels": "Five named arm joints plus gripper",
            "jog_angle_unit": "degrees",
            "default_jog_degrees": 6,
            "maximum_joint_speed_rad_s": 0.25,
            "targets": {
                "simulation": "http://127.0.0.1:8892",
                "hardware": "http://127.0.0.1:8792",
            },
            "guards": "RUA lease, revision, calibration limits and station guards; direct jogging is separate from reviewed trajectory drift monitoring.",
        },
        "schemas": {
            "scene": Reconstruction.model_json_schema(),
            "route": Route.model_json_schema(),
            "survey": Survey.model_json_schema(),
        },
        "drift_bounds": drift_bounds(),
        "skills": sorted(skills()),
        "tools": definitions(),
        "hardware": "Use robotics_execute only for a reviewed submission and user-authorized physical motion. Physical preflight requires a measured survey and optical calibration for wrist monitoring.",
    }


async def robotics_skill(params):
    directory = skills().get(params.name)
    if directory is None:
        raise ValueError(
            "Unknown skill. Run make agent-setup and inspect robotics_capabilities"
        )
    return {
        "name": params.name,
        "directory": str(directory.resolve()),
        "instructions": (directory / "SKILL.md").read_text(),
    }


async def robotics_status(params):
    from application.capture import HARDWARE
    from hebbian_rua import StationClient

    async with (
        asyncio.timeout(6),
        StationClient(server=HARDWARE, media_server=HARDWARE) as station,
    ):
        state = await station.state()
        return {
            "station": HARDWARE,
            "state": state.model_dump(mode="json"),
            "cameras": await station.camera_names(),
        }


async def adb_devices(params):
    from robotics_tools.adb_capture import devices

    return await asyncio.to_thread(devices)


async def adb_camera_photo(params):
    from robotics_tools.adb_capture import photo

    metadata, preview = await asyncio.to_thread(
        photo, params.serial, params.warmup_seconds, params.timeout_seconds
    )
    source = Path(metadata["path"])
    out = new_episode("scene-photo")
    original = "original" + source.suffix
    shutil.copyfile(source, out / original)
    (out / "photo.jpg").write_bytes(preview)
    save(
        out / "camera.json",
        {
            **metadata,
            "role": "exocentric_scene_context",
            "synchronized": False,
            "calibrated_for_execution": False,
        },
    )
    seal(out, "scene-photo-manifest.json", SCENE_PHOTO_FILES)
    return {
        **describe(out),
        "path": str(out / original),
        "camera": metadata,
        "role": "exocentric_scene_context",
        "synchronized": False,
        "calibrated_for_execution": False,
        "image": {
            "mimeType": "image/jpeg",
            "data": base64.b64encode(preview).decode("ascii"),
        },
    }


async def robotics_reconstruct(params):
    return await asyncio.to_thread(reconstruct_scene, params)


def reconstruct_scene(params):
    from application import agent

    source = episode_path(params.episode_id)
    names = verified_files(
        source, "capture-manifest.json", CAPTURE_FILES, {"photo.jpg", "capture.json"}
    )
    capture = Capture.model_validate_json((source / "capture.json").read_bytes())
    if capture.source == "fixture":
        raise ValueError(
            "Use fixture-scene.json for synthetic captures; hosted reconstruction requires a physical/photo capture."
        )
    if digest(calibrated_config().read_bytes()) != capture.config_sha256:
        raise ValueError("Robot configuration changed after capture")
    if params.survey and params.survey.camera != capture.camera:
        raise ValueError("Survey camera does not match capture")
    overview = (
        (source / "overview.jpg").read_bytes() if "overview.jpg" in names else None
    )
    camera_metadata = None
    if params.scene_photo_episode_id:
        context = episode_path(params.scene_photo_episode_id)
        verified_files(
            context,
            "scene-photo-manifest.json",
            SCENE_PHOTO_FILES,
            {"photo.jpg", "camera.json"},
        )
        camera_metadata = json.loads((context / "camera.json").read_bytes())
        from datetime import datetime

        stamp = datetime.fromisoformat(camera_metadata["captured_at"]).timestamp()
        if not 0 <= time.time() - stamp <= 900:
            raise ValueError("ADB scene photo expired; capture a new exocentric photo")
        overview = (context / "photo.jpg").read_bytes()
    scene = agent.reconstruct(
        (source / "photo.jpg").read_bytes(),
        params.survey,
        overview,
        overview_context=(
            "The second image is an unsynchronized, uncalibrated ADB phone-camera "
            "view for object/shape context only. Do not use it for metric stereo or "
            "infer camera-to-base calibration. Anchor metric geometry to the supplied "
            "survey; record uncertainty when correspondence or scale is unresolved."
            if camera_metadata
            else None
        ),
    )
    out = new_episode("reconstruction")
    copy_files(source, out, names)
    if camera_metadata:
        (out / "scene-context.jpg").write_bytes(overview)
        save(out / "scene-context.json", camera_metadata)
    save(out / "reconstructed-scene.json", scene)
    provenance = {
        "provider": agent.AGENT,
        "environment": "remote",
        "source_capture_id": params.episode_id,
        "scene_photo_episode_id": params.scene_photo_episode_id,
        "geometry": "conservative boxes and open trays",
        "uncertainties": scene.uncertainties,
    }
    save(out / "modelling.json", provenance)
    seal(out, "capture-manifest.json", CAPTURE_FILES)
    return {
        **describe(out),
        "capture_id": out.name,
        "scene": scene.model_dump(mode="json"),
        **provenance,
    }


async def robotics_capture(params):
    if params.source == "mock":
        from simulation.mock_scene import capture_mock

        return await asyncio.to_thread(capture_mock)
    if params.source == "fixture":
        return await asyncio.to_thread(capture_fixture)
    from application.capture import physical
    from robotics_tools.calibration import load, check_image, check_capture

    profile = load() if params.camera in {"wrist", "usb:0"} else None
    camera = profile["camera"] if profile else params.camera
    capture, image, overview = await physical(camera, params.overview_camera)
    if profile:
        check_image(profile, image)
        check_capture(profile, capture)
    out = new_episode("capture")
    if profile:
        save(out / "wrist-calibration.json", profile)
    save(out / "capture.json", capture)
    (out / "photo.jpg").write_bytes(image)
    if overview:
        (out / "overview.jpg").write_bytes(overview)
    seal(out, "capture-manifest.json", CAPTURE_FILES)
    return describe(out)


def capture_fixture():
    from application.workflow import fixture

    capture, image, overview, scene = fixture()
    out = new_episode("capture")
    save(out / "capture.json", capture)
    save(out / "fixture-scene.json", scene)
    (out / "photo.jpg").write_bytes(image)
    if overview:
        (out / "overview.jpg").write_bytes(overview)
    seal(out, "capture-manifest.json", CAPTURE_FILES)
    return describe(out)


async def robotics_build_environment(params):
    return await asyncio.to_thread(build_environment, params)


def build_environment(params):
    from application.geometry import fuse
    from simulation.agent_rollout import build, mj
    from simulation.review import calibrate_wrist, scene_preview

    source = episode_path(params.episode_id)
    names = verified_files(
        source, "capture-manifest.json", CAPTURE_FILES, {"photo.jpg", "capture.json"}
    )
    capture = Capture.model_validate_json((source / "capture.json").read_bytes())
    if digest(calibrated_config().read_bytes()) != capture.config_sha256:
        raise ValueError("Robot configuration changed after capture")
    survey = params.survey
    if survey and survey.camera != capture.camera:
        raise ValueError("Survey camera does not match capture")
    out = new_episode("environment")
    copy_files(source, out, names)
    scene = params.scene.model_copy(deep=True)
    if survey:
        save(out / "survey.json", survey)
        if survey.overview and capture.source == "station":
            if (
                survey.overview.camera != capture.overview_camera
                or "overview.jpg" not in names
            ):
                raise ValueError("Survey requires the matching overview capture")
            save(
                out / "stereo.json",
                fuse(
                    scene,
                    capture,
                    survey,
                    (out / "photo.jpg").read_bytes(),
                    (out / "overview.jpg").read_bytes(),
                ),
            )
    save(out / "scene.json", scene)
    if "mock-scene.mjb" in names:
        from simulation.agent_rollout import initialize

        expected = Reconstruction.model_validate_json(
            (source / "fixture-scene.json").read_bytes()
        )
        if scene != expected:
            raise ValueError(
                "Mock mesh geometry is fixed. Use the exact fixture-scene.json descriptor."
            )
        model = mj.MjModel.from_binary_path(str(source / "mock-scene.mjb"))
        prepared = initialize(model, mj.MjData(model), capture)
    else:
        prepared = build(scene, capture)
    optics = survey.wrist if survey else None
    if capture.source == "station" and "wrist-calibration.json" in names:
        from types import SimpleNamespace

        profile = json.loads((source / "wrist-calibration.json").read_bytes())
        if optics:
            if any(
                optics.model_dump(mode="json")[key] != value
                for key, value in profile["optics"].items()
            ):
                raise ValueError(
                    "Survey wrist optics differ from the captured calibration"
                )
        else:
            optics = SimpleNamespace(**profile["optics"])
    calibrate_wrist(prepared[0], prepared[1], optics)
    mj.mj_saveModel(prepared[0], str(out / "scene.mjb"))
    scene_preview(out, prepared)
    seal(out, "environment-manifest.json", ENVIRONMENT_FILES)
    return {
        **describe(out),
        "scene_matched": capture.source == "station" and verified_scene(scene, survey),
    }


async def robotics_simulate(params):
    return await asyncio.to_thread(simulate_route, params)


def simulate_route(params):
    from application.contracts import Survey
    from simulation.agent_rollout import initialize, mj, simulate
    from simulation.review import render_review

    source = episode_path(params.episode_id)
    names = verified_files(
        source,
        "environment-manifest.json",
        ENVIRONMENT_FILES,
        {"photo.jpg", "capture.json", "scene.json", "scene.mjb"},
    )
    capture = Capture.model_validate_json((source / "capture.json").read_bytes())
    if digest(calibrated_config().read_bytes()) != capture.config_sha256:
        raise ValueError("Robot configuration changed after environment construction")
    if not params.route.reachable:
        raise ValueError(params.route.reason)
    scene = Reconstruction.model_validate_json((source / "scene.json").read_bytes())
    survey = (
        Survey.model_validate_json((source / "survey.json").read_bytes())
        if "survey.json" in names
        else None
    )
    out = new_episode("submission")
    copy_files(source, out, names)
    (out / "request.txt").write_text(params.goal)
    save(out / "route.json", params.route)
    try:
        model = mj.MjModel.from_binary_path(str(out / "scene.mjb"))
        prepared = initialize(model, mj.MjData(model), capture)
        sequence, traces = simulate(prepared, params.route, capture, out)
        render_review(
            out, prepared, scene, capture, params.route, traces, survey, params.goal
        )
    except Exception as exc:
        save(out / "planning-failure.json", {"reason": str(exc)})
        raise ValueError(
            f"{out.name}: {exc}. Revise the route and simulate the same environment again."
        ) from exc
    save(out / "sequence.json", sequence.model_dump(mode="json", exclude_none=True))
    save(out / "trace.json", traces)
    files = SUBMISSION_FILES | (
        names
        & {
            "overview.jpg",
            "survey.json",
            "stereo.json",
            "scene-context.jpg",
            "scene-context.json",
            "modelling.json",
            "reconstructed-scene.json",
        }
    )
    matched = capture.source == "station" and verified_scene(scene, survey)
    save(
        out / "submission.json",
        {
            "version": 2,
            "scene_matched": matched,
            "files": {
                name: digest((out / name).read_bytes()) for name in sorted(files)
            },
            "bounds": drift_bounds(),
        },
    )
    return {**describe(out), "scene_matched": matched, "moves": len(sequence.steps)}


async def robotics_artifact(params):
    path = episode_path(params.episode_id) / params.name
    if not path.is_file() or path.resolve().parent != path.parent:
        raise ValueError("Artifact must be a regular file inside the episode")
    # Return only known episode artifact types. Binary model and video stay on disk.
    if path.suffix not in {
        ".json",
        ".txt",
        ".jpg",
        ".png",
        ".gif",
        ".mp4",
        ".mjb",
        ".html",
    }:
        raise ValueError("Unsupported artifact type")
    result = {"path": str(path), "bytes": path.stat().st_size}
    if path.suffix in {".jpg", ".png"} and path.stat().st_size <= 2_000_000:
        result["image"] = {
            "mimeType": "image/jpeg" if path.suffix == ".jpg" else "image/png",
            "data": base64.b64encode(path.read_bytes()).decode("ascii"),
        }
    elif path.suffix in {".json", ".txt"}:
        if path.stat().st_size > 2_000_000:
            raise ValueError(
                "Artifact exceeds 2 MB. Read the returned local file with your harness"
            )
        result["text"] = path.read_text()
    return result


async def robotics_inspect(params):
    from hardware.execute import load_bundle

    path = episode_path(params.episode_id)
    if (path / "mock-submission.json").is_file():
        from simulation.mock_pickup import inspect_pickup

        return inspect_pickup(path)
    capture, scene, survey, sequence, paths, *_ = load_bundle(path)
    return {
        **describe(path),
        "source": capture.source,
        "moves": len(paths),
        "scene_matched": verified_scene(scene, survey),
        "sequence": sequence.model_dump(mode="json", exclude_none=True),
    }


async def robotics_preflight(params):
    await monitored_execution(params.episode_id, "preflight")
    return {"episode_id": params.episode_id, "preflight": "passed"}


async def robotics_execute(params):
    path = episode_path(params.episode_id)
    await monitored_execution(params.episode_id, "execute")
    return {**describe(path), "execution": "completed"}


class ExecutionEscalation(RuntimeError):
    def __init__(self, message, escalation):
        super().__init__(message)
        self.escalation = escalation


async def monitored_execution(episode_id, mode):
    from hardware.execute import run, StopUnconfirmed

    path = episode_path(episode_id)
    try:
        await run(path, mode)
    except Exception as exc:
        request_path = path / "replan-request.json"
        request = (
            json.loads(request_path.read_bytes()) if request_path.is_file() else {}
        )
        # Eligibility/validation failures also return to the orchestrator. Never
        # infer a confirmed stop from the absence of a successful command record.
        operator_required = (
            isinstance(exc, StopUnconfirmed)
            or request.get("ready_for_planning") is False
        )
        route_path = path / "route.json"
        route = json.loads(route_path.read_bytes()) if route_path.is_file() else {}
        escalation = {
            "episode_id": episode_id,
            "stage": mode,
            "reason": str(exc),
            "cause": type(exc).__name__,
            "status": "operator_required" if operator_required else "replan_required",
            "ready_for_planning": not operator_required,
            "execution_attempted": (path / "execution-started.json").exists(),
            "completed_moves": request.get("completed_moves", []),
            "original_goal": (path / "request.txt").read_text()
            if (path / "request.txt").is_file()
            else None,
            "absolute_targets_m": route.get("targets_m", []),
            "next_action": "operator_recovery"
            if operator_required
            else "recapture_reconstruct_simulate_inspect_review",
            "requires_new_submission": True,
            "automatic_resume": False,
        }
        save(path / "orchestration-escalation.json", escalation)
        raise ExecutionEscalation(str(exc), escalation) from exc


async def robotics_stop(params):
    from application.capture import HARDWARE
    from hebbian_rua import StationClient

    async with asyncio.timeout(5), StationClient(server=HARDWARE) as station:
        result = await station.arm("arm").stop()
        if not result.completed:
            raise RuntimeError(f"RUA stop unconfirmed: {result.detail}")
        return {"stopped": True, "detail": result.detail}


async def robotics_trace_note(params):
    from robotics_tools import tracing

    tracing.record("agent_note", phase=params.phase, summary=params.summary)
    return {"recorded": True, "session_id": tracing.SESSION}


async def robotics_trace_report(params):
    from robotics_tools import tracing

    return tracing.report()


async def robotics_mock_execute(params):
    from simulation.mock_execution import replay

    return await asyncio.to_thread(replay, params)


async def robotics_plan_pickup(params):
    from simulation.mock_pickup import plan_pickup

    return await asyncio.to_thread(plan_pickup, params)


async def robotics_joint_state(params):
    from robotics_tools.joints import state

    return await state(params)


async def robotics_control_stop(params):
    from hebbian_rua import StationClient
    from robotics_tools.joints import endpoint, stop

    async with StationClient(server=endpoint(params.target)) as station:
        await stop(station)
    return {"stopped": True, "target": params.target}


async def robotics_control_camera(params):
    import base64
    from hebbian_rua import StationClient
    from robotics_tools.joints import endpoint

    if params.target == "hardware" and params.camera == "wrist":
        from application.usb import snapshot
        from robotics_tools.calibration import load, check_image

        profile = load()
        jpeg, stamp = await snapshot(profile["camera"])
        check_image(profile, jpeg)
        return {
            "target": "hardware",
            "camera": profile["camera"],
            "captured_unix_ns": int(stamp * 1e9),
            "calibration": profile,
            "image": {
                "data": base64.b64encode(jpeg).decode("ascii"),
                "mimeType": "image/jpeg",
            },
        }

    async with (
        asyncio.timeout(8),
        StationClient(
            server=endpoint(params.target), media_server=endpoint(params.target)
        ) as station,
    ):
        camera = (
            f"sim_{params.camera}" if params.target == "simulation" else params.camera
        )
        frame = await station.camera_jpeg(camera)
    return {
        "target": params.target,
        "camera": params.camera,
        "captured_unix_ns": int(frame.captured_at_unix_ns)
        if frame.captured_at_unix_ns
        else None,
        "image": {
            "data": base64.b64encode(frame.jpeg).decode("ascii"),
            "mimeType": "image/jpeg",
        },
    }


async def robotics_arm_power(params):
    from robotics_tools.joints import power

    return await power(params)


async def robotics_wrist_move(params):
    from web_controls.wrist_stream import timed_move

    return await timed_move(params)


async def robotics_jog_joint(params):
    from robotics_tools.joints import move

    return await move(params)


async def robotics_set_gripper(params):
    from robotics_tools.joints import move

    return await move(params, gripper=True)


async def robotics_calibration(params):
    if params.target == "simulation":
        return {
            "target": "simulation",
            "source": "simulation model",
            "physical_calibration_applied": False,
        }
    from robotics_tools.calibration import load

    return load()
