"""Staged scoop pickup with an explicit, gated MuJoCo grasp constraint."""

import json
import math

import cv2
import numpy as np
from hebbian_rua.client.contract.station_api import ActionSequenceRequest

from application.contracts import (
    Capture,
    Reconstruction,
    Route,
    TOOL_M,
    SPEED,
    digest,
    drift_bounds,
    save,
)
from robotics_tools.operations import (
    ENVIRONMENT_FILES,
    verified_files,
    episode_path,
    new_episode,
    copy_files,
    describe,
)
from simulation.agent_rollout import mj, initialize, solve, check_contacts, Rejected
from simulation.review import render_review


PICKUP_FILES = frozenset(
    [
        "capture.json",
        "scene.json",
        "scene.mjb",
        "mock-scene.mjb",
        "sequence.json",
        "trace.json",
        "route.json",
        "pickup-result.json",
        "waypoints.json",
        "trajectory.mp4",
        "review.html",
        "scene.jpg",
        "photo.jpg",
        "overview.jpg",
        "request.txt",
    ]
)


def solve_pose(model, data, qids, limits, target):
    probe = mj.MjData(model)
    probe.qpos[:] = data.qpos
    tcp = model.site("arm_gripper_frame").id
    dofs = [
        int(model.joint(model.jnt_qposadr.tolist().index(int(q))).dofadr[0])
        for q in qids
    ]
    # Use an angled approach within the calibrated wrist range, with horizontal jaw closure.
    heading = math.atan2(target[1], target[0] - 0.03)
    closing = np.array([-math.sin(heading), math.cos(heading), 0.0])
    approach = np.array([math.cos(heading), math.sin(heading), -1.0]) / math.sqrt(2)
    desired = np.column_stack((closing, np.cross(approach, closing), approach))
    jp, jr = np.zeros((3, model.nv)), np.zeros((3, model.nv))
    for _ in range(500):
        mj.mj_forward(model, probe)
        position = np.asarray(target) - probe.site_xpos[tcp]
        rotation = cv2.Rodrigues(desired @ probe.site_xmat[tcp].reshape(3, 3).T)[
            0
        ].ravel()
        if np.linalg.norm(position) < 0.002 and np.linalg.norm(rotation) < 0.10:
            return probe.qpos[qids].copy()
        mj.mj_jacSite(model, probe, jp, jr, tcp)
        jac = np.vstack([jp[:, dofs], 0.035 * jr[:, dofs]])
        error = np.r_[position, 0.035 * rotation]
        delta = jac.T @ np.linalg.solve(jac @ jac.T + 0.00002 * np.eye(6), error)
        probe.qpos[qids] = np.clip(
            probe.qpos[qids] + np.clip(delta, -0.09, 0.09), limits[:, 0], limits[:, 1]
        )
    raise Rejected(f"Pickup pose unreachable at {np.asarray(target).tolist()}")


def floor_height(model, data, body):
    heights = []
    for geom in range(model.ngeom):
        if model.geom_bodyid[geom] != body or model.geom_group[geom] != 2:
            continue
        mesh = model.geom_dataid[geom]
        offset, count = model.mesh_vertadr[mesh], model.mesh_vertnum[mesh]
        points = model.mesh_vert[offset : offset + count]
        world = points @ data.geom_xmat[geom].reshape(3, 3).T + data.geom_xpos[geom]
        heights.append(float(world[:, 2].min()))
    return min(heights)


def plan_pickup(params):
    source = episode_path(params.episode_id)
    names = verified_files(
        source,
        "environment-manifest.json",
        ENVIRONMENT_FILES,
        {"photo.jpg", "capture.json", "scene.json", "scene.mjb", "mock-scene.mjb"},
    )
    capture = Capture.model_validate_json((source / "capture.json").read_bytes())
    if capture.source != "fixture":
        raise ValueError("Pickup pilot requires the simulated mesh workspace")
    scene = Reconstruction.model_validate_json((source / "scene.json").read_bytes())
    model = mj.MjModel.from_binary_path(str(source / "scene.mjb"))
    prepared = initialize(model, mj.MjData(model), capture)
    _, data, qids, aids, limits = prepared
    initial = mj.MjData(model)
    mj.mj_copyData(initial, model, data)
    prepared = (model, initial, qids, aids, limits)
    out = new_episode("pickup")
    copy_files(source, out, names)
    (out / "request.txt").write_text(params.goal)
    scoop = model.body("demo_litter_scoop_litter_scoop").id
    grip = model.body("arm_gripper_link").id
    jaw_body = model.body("arm_moving_jaw_so101_v1_link").id
    allowed = {
        frozenset((0, scoop)),
        frozenset((grip, scoop)),
        frozenset((jaw_body, scoop)),
    }
    tcp = model.site("arm_gripper_frame").id
    jaw_joint = model.joint("arm_gripper")
    jaw_id = model.actuator("arm_gripper").id
    paths, steps, stages = [], [], []
    jaw = capture.jaw
    attached = False
    origin = data.xpos[scoop].copy()
    handle_local = np.array([-0.085, 0.0, 0.012])
    handle = data.xpos[scoop] + data.xmat[scoop].reshape(3, 3) @ handle_local
    grasp = np.array([handle[0], handle[1], 0.028])
    hover = grasp + [0.0, 0.0, 0.10]

    def snapshot(t, label):
        return dict(
            t=float(t),
            q=data.qpos[qids].tolist(),
            xyz=data.site_xpos[tcp].tolist(),
            jaw_rad=float(data.qpos[jaw_joint.qposadr[0]]),
            stage=label,
            state_qpos=data.qpos.tolist(),
            scoop_m=data.xpos[scoop].tolist(),
        )

    def move(target, label, opening=None, oriented=True, hold=0.7):
        nonlocal jaw
        start = data.qpos[qids].copy()
        goal = (
            solve_pose(model, data, qids, limits, target)
            if oriented
            else solve(model, data, qids, limits, np.asarray(target))
        )
        if opening is not None:
            jaw = opening
        seconds = max(hold, 1.875 * float(np.max(abs(goal - start))) / SPEED)
        start_jaw = float(data.qpos[jaw_joint.qposadr[0]])
        path = [snapshot(0, label)]
        ticks = math.ceil((seconds + 0.6) / model.opt.timestep)
        for tick in range(1, ticks + 1):
            t = tick * model.opt.timestep
            u = min(1.0, max(0.0, (t - 0.10) / max(seconds - 0.10, 0.2)))
            blend = u**3 * (10 - 15 * u + 6 * u * u)
            data.ctrl[aids] = start + (goal - start) * blend
            data.ctrl[jaw_id] = start_jaw + (jaw * 1.5 - start_jaw) * blend
            mj.mj_step(model, data)
            mj.mj_forward(model, data)
            check_contacts(model, data, allowed)
            if (
                not np.isfinite(data.qpos).all()
                or np.any(data.qpos[qids] < limits[:, 0] - 0.005)
                or np.any(data.qpos[qids] > limits[:, 1] + 0.005)
            ):
                raise Rejected(f"{label} exceeded calibrated joint bounds")
            if tick % 8 == 0 or tick == ticks:
                path.append(snapshot(t, label))
        error = float(np.linalg.norm(data.site_xpos[tcp] - target))
        if error > TOOL_M:
            raise Rejected(f"{label} settling error {error:.4f} m")
        steps.append(
            {
                "arms": {
                    "arm": {
                        "goal": {"kind": "joints", "joints": goal.tolist()},
                        "gripper_opening": jaw,
                        "at_seconds": float(seconds),
                        "max_joint_speed": SPEED,
                    }
                }
            }
        )
        paths.append(path)
        stages.append(
            {
                "label": label,
                "tool_error_m": error,
                "jaw_fraction": float(data.qpos[jaw_joint.qposadr[0]]) / 1.5,
                "scoop_m": data.xpos[scoop].tolist(),
                "duration_s": path[-1]["t"],
            }
        )

    try:
        current = data.site_xpos[tcp].copy()
        move(current + [0.0, 0.0, 0.035], "Clear workspace", oriented=False)
        move(
            data.site_xpos[tcp].copy(),
            "Open gripper",
            opening=0.85,
            oriented=False,
            hold=1.0,
        )
        move(hover, "Approach handle")
        for z in np.linspace(hover[2], grasp[2], 4)[1:]:
            move(np.array([grasp[0], grasp[1], z]), "Descend to handle")
        move(grasp, "Close gripper", opening=0.15, hold=1.2)
        measured_handle = (
            data.xpos[scoop] + data.xmat[scoop].reshape(3, 3) @ handle_local
        )
        separation = float(np.linalg.norm(data.site_xpos[tcp] - measured_handle))
        fraction = float(data.qpos[jaw_joint.qposadr[0]]) / 1.5
        if separation > 0.025 or fraction > 0.55:
            raise Rejected(
                f"Mock grasp gate failed, handle distance {separation:.4f} m, jaw {fraction:.3f}"
            )
        equality = model.equality("demo_grasp").id
        rotation = data.xmat[grip].reshape(3, 3)
        relative = rotation.T @ (data.xpos[scoop] - data.xpos[grip])
        quat = np.empty(4)
        mj.mju_mat2Quat(quat, (rotation.T @ data.xmat[scoop].reshape(3, 3)).ravel())
        model.eq_data[equality, 3:6] = relative
        model.eq_data[equality, 6:10] = quat
        data.eq_active[equality] = True
        attached = True
        origin = data.xpos[scoop].copy()
        grasp_pose = data.site_xpos[tcp].copy()
        move(grasp_pose, "Verify mock grasp", hold=0.8)
        for z in np.linspace(grasp_pose[2], grasp_pose[2] + params.lift_height_m, 5)[
            1:
        ]:
            move(np.array([grasp_pose[0], grasp_pose[1], z]), "Lift scoop")
        move(
            np.array(
                [grasp_pose[0], grasp_pose[1], grasp_pose[2] + params.lift_height_m]
            ),
            "Hold and verify",
            hold=2.0,
        )
        lift = float(data.xpos[scoop, 2] - origin[2])
        clearance = floor_height(model, data, scoop)
        if (
            lift < params.lift_height_m - TOOL_M
            or clearance < params.lift_height_m - TOOL_M
        ):
            raise Rejected(
                f"Pickup verification failed, lift {lift:.4f} m, clearance {clearance:.4f} m"
            )
        measured = {
            "object_lift_m": lift,
            "minimum_object_height_m": clearance,
            "grasp_gate_distance_m": separation,
            "jaw_fraction_at_grasp": fraction,
            "grasp_model": "Proximity- and closure-gated MuJoCo weld",
            "hold_s": 2.0,
            "stages": stages,
            "grasp_attached": attached,
        }
        route = Route(
            reachable=True,
            reason="Staged constraint-assisted mock pickup",
            targets_m=[row[-1]["xyz"] for row in paths],
        )
        sequence = ActionSequenceRequest.model_validate({"steps": steps})
        mj.mj_saveModel(model, str(out / "scene.mjb"))
        save(out / "sequence.json", sequence.model_dump(mode="json", exclude_none=True))
        save(out / "trace.json", paths)
        save(out / "route.json", route)
        save(out / "pickup-result.json", measured)
        render_review(out, prepared, scene, capture, route, paths, None, params.goal)
        save(
            out / "mock-submission.json",
            {
                "version": 1,
                "kind": "scoop_pickup",
                "bounds": drift_bounds(),
                "files": {
                    name: digest((out / name).read_bytes()) for name in PICKUP_FILES
                },
            },
        )
        return {
            **describe(out),
            "moves": len(paths),
            "measurement": measured,
            "mode": "simulation",
        }
    except Exception as exc:
        save(
            out / "planning-failure.json",
            {"reason": str(exc), "completed_stages": stages},
        )
        raise ValueError(f"{out.name}: {exc}") from exc


def load_pickup(directory):
    value = json.loads((directory / "mock-submission.json").read_bytes())
    if (
        value["version"] != 1
        or value["kind"] != "scoop_pickup"
        or value["bounds"] != drift_bounds()
    ):
        raise ValueError("Invalid mock pickup submission")
    if set(value["files"]) != PICKUP_FILES:
        raise ValueError("Incomplete mock pickup submission")
    for name, expected in value["files"].items():
        path = directory / name
        if (
            path.resolve().parent != directory.resolve()
            or digest(path.read_bytes()) != expected
        ):
            raise ValueError("Mock pickup artifact changed")
    capture = Capture.model_validate_json((directory / "capture.json").read_bytes())
    if capture.source != "fixture":
        raise ValueError("Pickup replay requires a fixture")
    scene = Reconstruction.model_validate_json((directory / "scene.json").read_bytes())
    sequence = ActionSequenceRequest.model_validate_json(
        (directory / "sequence.json").read_bytes()
    )
    rows = json.loads((directory / "trace.json").read_bytes())
    paths = [np.array([[r["t"], *r["q"], *r["xyz"]] for r in path]) for path in rows]
    return capture, scene, None, sequence, paths


def inspect_pickup(directory):
    _, _, _, sequence, paths = load_pickup(directory)
    return {
        **describe(directory),
        "source": "fixture",
        "moves": len(paths),
        "sequence": sequence.model_dump(mode="json", exclude_none=True),
        "measurement": json.loads((directory / "pickup-result.json").read_bytes()),
    }
