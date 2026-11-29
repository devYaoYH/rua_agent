"""Camera → Antigravity scene and route → local MuJoCo → RUA submission bundle."""

import argparse
import asyncio
import io
import json
import shutil
import sys
import tempfile
import time
from pathlib import Path

from PIL import Image

from application import agent
from application.geometry import fuse
from simulation.review import calibrate_wrist, render_review, scene_preview
from application.capture import physical
from application.contracts import (
    Box,
    Capture,
    ROOT,
    Reconstruction,
    Route,
    Survey,
    calibrated_config,
    calibration,
    digest,
    drift_bounds,
    save,
    verified_scene,
)
from simulation.agent_rollout import Rejected, build, initialize, mj, simulate


def fixture():
    scene = Reconstruction(
        table_z_m=0.0,
        obstacles=[
            Box(name="block", center_m=(0.41, -0.065, 0.025), size_m=(0.05, 0.05, 0.05))
        ],
        uncertainties=[],
    )
    capture = Capture(
        source="fixture",
        camera="synthetic",
        robot="so101-mujoco",
        captured_s=time.time(),
        joints=(0.0, -0.9, 0.9, 0.3, 0.0),
        jaw=0.35,
        tool_m=(0, 0, 0),
        config_sha256=digest(calibrated_config().read_bytes()),
        calibration_sha256=calibration()[1],
    )
    model, data, *_ = build(scene, capture)
    capture = capture.model_copy(
        update={"tool_m": tuple(data.site("arm_gripper_frame").xpos)}
    )
    camera = mj.MjvCamera()
    camera.lookat[:] = [0.13, 0, 0.12]
    camera.distance, camera.azimuth, camera.elevation = 0.76, 130, -26
    with mj.Renderer(model, 320, 480) as renderer:
        renderer.update_scene(data, camera=camera)
        contents = io.BytesIO()
        Image.fromarray(renderer.render()).save(contents, format="JPEG")
        overview = contents.getvalue()
        renderer.update_scene(data, camera="arm_wrist")
        contents = io.BytesIO()
        Image.fromarray(renderer.render()).save(contents, format="JPEG")
    return capture, contents.getvalue(), overview, scene


def episode(args):
    survey = (
        Survey.model_validate_json(args.survey.read_bytes()) if args.survey else None
    )
    runs = ROOT / "runs"
    runs.mkdir(exist_ok=True)
    out = Path(tempfile.mkdtemp(prefix="agent-", dir=runs))
    print(f"Episode {out}", flush=True)
    overview = None
    known_scene = None
    if args.reuse_scene:
        stored = args.reuse_scene
        if (stored / "reconstruction.json").exists():
            manifest = json.loads((stored / "reconstruction.json").read_bytes())
            names = set(manifest["files"])
            required = {"scene.json", "capture.json", "photo.jpg", "scene.mjb"}
            if manifest["version"] != 1 or not required <= names <= required | {
                "overview.jpg",
                "survey.json",
                "stereo.json",
            }:
                raise ValueError("Incomplete reconstruction")
            if any(
                digest((stored / name).read_bytes()) != manifest["files"][name]
                for name in names
            ):
                raise ValueError("Saved reconstruction changed")
            scene = Reconstruction.model_validate_json(
                (stored / "scene.json").read_bytes()
            )
            capture = Capture.model_validate_json(
                (stored / "capture.json").read_bytes()
            )
            survey = (
                Survey.model_validate_json((stored / "survey.json").read_bytes())
                if "survey.json" in names
                else None
            )
            image = (stored / "photo.jpg").read_bytes()
        else:
            from hardware.execute import load_bundle

            capture, scene, survey, _, _, image = load_bundle(stored)
            names = set(json.loads((stored / "submission.json").read_bytes())["files"])
        if args.offline and capture.source != "fixture":
            raise ValueError(
                "Offline smoke tests require a synthetic fixture reconstruction"
            )
        if digest(calibrated_config().read_bytes()) != capture.config_sha256:
            raise ValueError("Saved scene used a different robot configuration")
        for filename in ("overview.jpg", "stereo.json"):
            if filename in names:
                shutil.copyfile(stored / filename, out / filename)
        if "overview.jpg" in names:
            overview = (out / "overview.jpg").read_bytes()
    elif args.fixture or args.scene_photo:
        capture, image, overview, known_scene = fixture()
        if args.scene_photo:
            # A saved photo lacks synchronized physical telemetry. Keep the template start simulation-only.
            with Image.open(args.scene_photo) as photo:
                contents = io.BytesIO()
                photo.convert("RGB").save(contents, format="JPEG", quality=93)
                image, overview, known_scene = contents.getvalue(), None, None
            capture = capture.model_copy(
                update={"camera": "imported-overview", "source": "photo"}
            )
    else:
        if survey and survey.camera != args.camera:
            raise ValueError("Survey camera does not match capture camera")
        second = args.overview_camera or (
            survey.overview.camera if survey and survey.overview else None
        )
        if second and survey and survey.mount != "wrist":
            raise ValueError("Paired capture requires the wrist as the primary camera")
        if survey and survey.overview and second != survey.overview.camera:
            raise ValueError("Overview calibration and capture camera differ")
        capture, image, overview = asyncio.run(physical(args.camera, second))
    (out / "photo.jpg").write_bytes(image)
    if overview:
        (out / "overview.jpg").write_bytes(overview)
    save(out / "capture.json", capture)
    if survey:
        save(out / "survey.json", survey)
    if not args.reuse_scene:
        if args.offline:
            scene = known_scene
        else:
            scene = agent.reconstruct(image, survey or known_scene, overview)
        if args.scene_photo:
            scene.uncertainties.append(
                "Imported overview has no synchronized base pose or camera calibration."
            )
        if survey and survey.overview and capture.source == "station":
            save(out / "stereo.json", fuse(scene, capture, survey, image, overview))
    save(out / "scene.json", scene)
    if args.reuse_scene and "scene.mjb" in names:
        model = mj.MjModel.from_binary_path(str(stored / "scene.mjb"))
        prepared = initialize(model, mj.MjData(model), capture)
    else:
        prepared = build(scene, capture)
        calibrate_wrist(prepared[0], prepared[1], survey.wrist if survey else None)
    mj.mj_saveModel(prepared[0], str(out / "scene.mjb"))
    scene_preview(out, prepared, scene)
    save(
        out / "reconstruction.json",
        {
            "version": 1,
            "files": {
                name: digest((out / name).read_bytes())
                for name in (
                    "scene.mjb",
                    "photo.jpg",
                    "scene.json",
                    "capture.json",
                    "overview.jpg",
                    "survey.json",
                    "stereo.json",
                )
                if (out / name).exists()
            },
        },
    )
    goal = args.goal or input("Goal for this setup (blank to exit)> ").strip()
    if not goal:
        return False
    (out / "request.txt").write_text(goal)
    context = getattr(args, "failure_context", "")
    feedback = context
    if context:
        save(out / "replan-context.json", json.loads(context))
    for attempt in range(1, 4):
        if args.offline:
            x, y, z = capture.tool_m
            route = Route(
                reachable=True,
                reason="Synthetic lateral reach",
                targets_m=[(x, y + 0.025, z)],
            )
        else:
            route = agent.propose(image, scene, capture, goal, feedback, overview)
        save(out / f"proposal-{attempt}.json", route)
        if not route.reachable:
            save(
                out / "planning-failure.json",
                {"reason": route.reason, "attempt": attempt},
            )
            raise ValueError(route.reason)
        try:
            sequence, traces = simulate(prepared, route, capture, out)
            render_review(out, prepared, scene, capture, route, traces, survey, goal)
            break
        except Rejected as exc:
            feedback = context + "\n" + str(exc)
            print(f"Simulation rejected proposal {attempt}: {feedback}", flush=True)
            if args.offline or attempt == 3:
                save(
                    out / "planning-failure.json",
                    {"reason": str(exc), "attempt": attempt},
                )
                raise
    # Publish the manifest last. A failed or interrupted rehearsal has no submission.
    save(out / "sequence.json", sequence.model_dump(mode="json", exclude_none=True))
    save(out / "trace.json", traces)
    save(out / "route.json", route)
    files = [
        "waypoints.json",
        "trajectory.mp4",
        "scene.mjb",
        "scene.jpg",
        "review.html",
        "request.txt",
        "photo.jpg",
        "capture.json",
        "scene.json",
        "route.json",
        "sequence.json",
        "trace.json",
        "trajectory.gif",
    ]
    files += [
        name
        for name in (
            "overview.jpg",
            "survey.json",
            "stereo.json",
            "replan-context.json",
        )
        if (out / name).is_file()
    ]
    matched = capture.source == "station" and verified_scene(scene, survey)
    save(
        out / "submission.json",
        {
            "version": 2,
            "scene_matched": matched,
            "files": {name: digest((out / name).read_bytes()) for name in files},
            "bounds": drift_bounds(),
        },
    )
    print(f"Review {out / 'review.html'}; scene matched to physical survey: {matched}")
    return True


def configure_replan(args, parent):
    from hardware.execute import load_bundle

    capture, _, survey, *_ = load_bundle(parent)
    request = json.loads((parent / "replan-request.json").read_bytes())
    if capture.source != "station" or not request.get("ready_for_planning"):
        raise ValueError(
            "Recover the station and confirm the arm has stopped before replanning"
        )
    args.goal = (parent / "request.txt").read_text()
    args.camera = capture.camera
    args.overview_camera = capture.overview_camera
    args.survey = getattr(args, "survey", None) or (
        parent / "survey.json" if survey else None
    )
    args.failure_context = json.dumps(
        {
            "parent": parent.name,
            "interruption": request,
            "original_targets_m": json.loads((parent / "route.json").read_bytes())[
                "targets_m"
            ],
            "instruction": "Plan remaining work from the fresh pose. Preserve the original absolute destination for relative requests. Account for partial motion.",
        }
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--overview-camera",
        help="Second synchronized RUA or USB camera paired with wrist",
    )
    parser.add_argument(
        "--scene-photo",
        type=Path,
        help="Reconstruct a saved overview photo for simulation",
    )
    parser.add_argument(
        "--reuse-scene",
        type=Path,
        help="Reuse a previous reconstruction and captured initial state",
    )
    parser.add_argument(
        "--replan",
        type=Path,
        help="Recapture and rehearse after a recorded drift or refusal",
    )
    parser.add_argument("--camera", default="wrist", help="RUA camera name")
    parser.add_argument("--survey", type=Path, help="Measured workspace JSON")
    parser.add_argument("--goal", help="Run once; otherwise listen on stdin")
    parser.add_argument(
        "--fixture", action="store_true", help="Use a rendered reference photo"
    )
    parser.add_argument(
        "--offline", action="store_true", help="Run deterministic synthetic smoke test"
    )
    args = parser.parse_args()
    if (
        sum(map(bool, (args.fixture, args.scene_photo, args.reuse_scene, args.replan)))
        > 1
    ):
        parser.error("Choose one scene source")
    if args.replan:
        configure_replan(args, args.replan)
    if args.offline:
        if args.goal or args.survey or not (args.fixture or args.reuse_scene):
            parser.error("--offline is only for the fixed --fixture smoke test")
        args.goal = "Move the tool 25 mm left at the same height"
    try:
        while True:
            try:
                if not episode(args) or args.goal:
                    return
            except (ValueError, RuntimeError, TimeoutError) as exc:
                if args.goal:
                    raise
                print(f"Episode failed: {exc}", file=sys.stderr)
                if input("Enter to capture again, q to quit> ").strip().lower() == "q":
                    return
    except (EOFError, KeyboardInterrupt):
        return


if __name__ == "__main__":
    main()
