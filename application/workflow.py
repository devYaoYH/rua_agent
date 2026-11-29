"""Camera → Antigravity scene and route → local MuJoCo → RUA submission bundle."""

import argparse
import asyncio
import io
import sys
import tempfile
import time
from pathlib import Path

from PIL import Image

from application import agent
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
from simulation.agent_rollout import Rejected, build, mj, simulate


def fixture():
    scene = Reconstruction(
        table_z_m=0.0,
        obstacles=[
            Box(name="block", center_m=(0.25, 0.12, 0.025), size_m=(0.05, 0.05, 0.05))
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
    return capture, contents.getvalue(), scene


def episode(args):
    survey = (
        Survey.model_validate_json(args.survey.read_bytes()) if args.survey else None
    )
    if args.fixture:
        capture, image, known_scene = fixture()
    else:
        capture, image = asyncio.run(physical(args.camera))
        if survey and survey.camera != args.camera:
            raise ValueError("Survey camera does not match capture camera")
    runs = ROOT / "runs"
    runs.mkdir(exist_ok=True)
    out = Path(tempfile.mkdtemp(prefix="agent-", dir=runs))
    print(f"Episode {out}", flush=True)
    (out / "photo.jpg").write_bytes(image)
    save(out / "capture.json", capture)
    if survey:
        save(out / "survey.json", survey)
    if args.offline:
        scene = known_scene
    else:
        scene = agent.reconstruct(
            image, survey or (known_scene if args.fixture else None)
        )
    save(out / "scene.json", scene)
    prepared = build(scene, capture)
    mj.mj_saveModel(prepared[0], str(out / "scene.mjb"))
    goal = args.goal or input("Goal for this setup (blank to exit)> ").strip()
    if not goal:
        return False
    (out / "request.txt").write_text(goal)
    feedback = ""
    for attempt in range(1, 4):
        if args.offline:
            x, y, z = capture.tool_m
            route = Route(
                reachable=True,
                reason="Synthetic lateral reach",
                targets_m=[(x, y + 0.025, z)],
            )
        else:
            route = agent.propose(image, scene, capture, goal, feedback)
        save(out / f"proposal-{attempt}.json", route)
        if not route.reachable:
            raise ValueError(route.reason)
        try:
            sequence, traces = simulate(prepared, route, capture, out)
            break
        except Rejected as exc:
            feedback = str(exc)
            print(f"Simulation rejected proposal {attempt}: {feedback}", flush=True)
            if args.offline or attempt == 3:
                raise
    # Publish the manifest last. A failed or interrupted rehearsal has no submission.
    save(out / "sequence.json", sequence.model_dump(mode="json", exclude_none=True))
    save(out / "trace.json", traces)
    save(out / "route.json", route)
    files = [
        "request.txt",
        "photo.jpg",
        "capture.json",
        "scene.json",
        "route.json",
        "sequence.json",
        "trace.json",
        "trajectory.gif",
    ]
    if survey:
        files.append("survey.json")
    matched = capture.source == "station" and verified_scene(scene, survey)
    save(
        out / "submission.json",
        {
            "version": 1,
            "scene_matched": matched,
            "files": {name: digest((out / name).read_bytes()) for name in files},
            "bounds": drift_bounds(),
        },
    )
    print(
        f"Rendered {out / 'trajectory.gif'}; scene matched to physical survey: {matched}"
    )
    return True


def main():
    parser = argparse.ArgumentParser(description=__doc__)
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
    if args.offline:
        if args.goal or args.survey or not args.fixture:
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
