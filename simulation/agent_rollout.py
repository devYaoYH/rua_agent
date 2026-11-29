"""Run local SO-101 inverse kinematics, contact checks and closed-loop physics."""

import math
import sys
import tomllib
import xml.etree.ElementTree as ET
from tempfile import TemporaryDirectory
from pathlib import Path

import numpy as np
from PIL import Image
from hebbian_rua.client.contract.station_api import ActionSequenceRequest

from application.contracts import JOINTS, SPEED, TOOL_M, calibrated_config
from simulation.launch import FIXTURE, arm_setup

sys.path.insert(0, str(FIXTURE))
from arm_config import ArmConfig
from mujoco_runtime import mujoco as mj
from scene import build_scene, command_delay_seconds
from settings import MujocoSettings


class Rejected(ValueError):
    """A candidate route failed a local physics check."""


def build(scene, capture):
    config = ArmConfig.model_validate_json(calibrated_config().read_bytes())
    if config.station.joint_names != JOINTS:
        raise ValueError("Unexpected joint order")
    tree = ET.parse(FIXTURE / "environment.xml")
    world = tree.find("worldbody")
    world.find("geom[@name='floor']").set("pos", f"0 0 {scene.table_z_m}")
    palette = [
        ".20 .55 .80",
        ".81 .60 .29",
        ".86 .36 .25",
        ".67 .32 .66",
        ".45 .70 .40",
        ".25 .72 .70",
        ".47 .49 .52",
        ".76 .73 .66",
    ]
    for i, obj in enumerate(scene.obstacles):
        body = ET.SubElement(
            world,
            "body",
            name=f"item_{i}",
            pos=" ".join(map(str, obj.center_m)),
            quat=f"{math.cos(obj.yaw_rad / 2)} 0 0 {math.sin(obj.yaw_rad / 2)}",
        )
        x, y, z = np.asarray(obj.size_m) / 2
        parts = [("solid", (0, 0, 0), (x, y, z))]
        if obj.kind == "open_tray":
            h = obj.wall_m / 2
            parts = [
                ("floor", (0, 0, -z + h), (x, y, h)),
                ("left", (0, y - h, 0), (x, h, z)),
                ("right", (0, -y + h, 0), (x, h, z)),
                ("front", (x - h, 0, 0), (h, y, z)),
                ("back", (-x + h, 0, 0), (h, y, z)),
            ]
        for label, pos, size in parts:
            ET.SubElement(
                body,
                "geom",
                name=f"obstacle_{i}_{label}",
                type="box",
                pos=" ".join(map(str, pos)),
                size=" ".join(str(s + 0.01) for s in size),
                group="3",
                rgba=".2 .55 .8 0",
            )
            ET.SubElement(
                body,
                "geom",
                name=f"object_{i}_{label}",
                type="box",
                pos=" ".join(map(str, pos)),
                size=" ".join(map(str, size)),
                contype="0",
                conaffinity="0",
                mass="0",
                rgba=f"{palette[i % len(palette)]} 1",
            )
    with TemporaryDirectory() as tmp:
        env = Path(tmp) / "world.xml"
        tree.write(env)
        model, data = build_scene({"arm": config}, MujocoSettings(environment=env))
    return initialize(model, data, capture)


def initialize(model, data, capture):
    names = [f"arm_{j}" for j in JOINTS]
    qids = np.array([model.joint(n).qposadr[0] for n in names])
    aids = np.array([model.actuator(n).id for n in names])
    joint_range = np.array([model.joint(n).range for n in names])
    if np.any(capture.joints < joint_range[:, 0]) or np.any(
        capture.joints > joint_range[:, 1]
    ):
        raise Rejected("Start is outside calibrated stops")
    jaw_range = [0.0, 1.5]
    if capture.source == "station":
        setup = tomllib.loads((arm_setup() / "setup.toml").read_text())["gripper"]
        jaw_range = [setup["closed_position_radians"], setup["open_position_radians"]]
    jaw = jaw_range[0] + capture.jaw * (jaw_range[1] - jaw_range[0])
    gripper = model.joint("arm_gripper")
    if not gripper.range[0] <= jaw <= gripper.range[1]:
        raise Rejected("Measured jaw is outside the simulated gripper travel")
    data.qpos[qids] = data.ctrl[aids] = capture.joints
    data.qpos[gripper.qposadr[0]] = data.ctrl[model.actuator("arm_gripper").id] = jaw
    mj.mj_forward(model, data)
    return model, data, qids, aids, joint_range


def solve(model, data, qids, limits, target):
    probe = mj.MjData(model)
    probe.qpos[:] = data.qpos
    jac = np.zeros((3, model.nv))
    site = model.site("arm_gripper_frame").id
    dofs = [model.joint(f"arm_{j}").dofadr[0] for j in JOINTS]
    for _ in range(240):
        mj.mj_forward(model, probe)
        error = target - probe.site_xpos[site]
        if np.linalg.norm(error) < 0.0015:
            return probe.qpos[qids].copy()
        mj.mj_jacSite(model, probe, jac, None, site)
        j = jac[:, dofs]
        delta = j.T @ np.linalg.solve(j @ j.T + 0.0001 * np.eye(3), error)
        probe.qpos[qids] = np.clip(
            probe.qpos[qids] + np.clip(delta, -0.075, 0.075), limits[:, 0], limits[:, 1]
        )
    raise Rejected(f"IK failed for {target.tolist()}")


def check_contacts(model, data, allowed_pairs=()):
    floor = model.geom("floor").id
    for contact in data.contact:
        a, b = int(contact.geom1), int(contact.geom2)
        body_a, body_b = model.geom_bodyid[[a, b]]
        if frozenset((int(body_a), int(body_b))) in allowed_pairs:
            continue
        # MuJoCo fuses static bodies into world. Only the fixed mount can touch the table.
        if floor in (a, b) and model.body(int(max(body_a, body_b))).name in (
            "world",
            "arm_base_link",
        ):
            continue
        if contact.dist <= 0 and not (body_a == body_b == 0):
            raise Rejected(
                f"Contact between {model.geom(a).name or model.body(int(body_a)).name} "
                f"and {model.geom(b).name or model.body(int(body_b)).name}"
            )


def simulate(prepared, route, capture, out):
    model, initial, qids, aids, limits = prepared
    data = mj.MjData(model)
    mj.mj_copyData(data, model, initial)
    tcp = model.site("arm_gripper_frame").id
    if np.linalg.norm(data.site_xpos[tcp] - capture.tool_m) > TOOL_M:
        raise Rejected("Measured start tool pose differs from model FK")
    has_mock = (
        mj.mj_name2id(model, mj.mjtObj.mjOBJ_BODY, "demo_litter_scoop_litter_scoop")
        >= 0
    )
    allowed_pairs = set()
    if has_mock and capture.source == "fixture":
        from simulation.mock_scene import contact_pairs

        allowed_pairs = contact_pairs(model, data)
    check_contacts(model, data, allowed_pairs)
    dt = model.opt.timestep
    delay = command_delay_seconds(model, "arm")
    frames, steps, traces = [], [], []
    with mj.Renderer(model, 320, 480) as renderer:
        camera = mj.MjvCamera()
        camera.lookat[:] = [0.13, 0, 0.12]
        camera.distance, camera.azimuth, camera.elevation = 0.76, 130, -26

        def frame():
            renderer.update_scene(data, camera=camera)
            return Image.fromarray(renderer.render()).convert(
                "P", palette=Image.Palette.ADAPTIVE
            )

        frames.append(frame())
        for target in route.targets_m:
            start = data.qpos[qids].copy()
            goal = solve(model, data, qids, limits, np.asarray(target))
            move_s = max(0.5, 1.875 * np.max(np.abs(goal - start)) / SPEED)
            path = [
                dict(
                    **({"state_qpos": data.qpos.tolist()} if has_mock else {}),
                    jaw_rad=float(data.joint("arm_gripper").qpos[0]),
                    t=0.0,
                    q=start.tolist(),
                    xyz=data.site_xpos[tcp].tolist(),
                )
            ]
            if move_s > 55 or data.time + move_s > 90:
                raise Rejected(
                    "Proposed route exceeds the supported rehearsal duration"
                )
            ticks = math.ceil((move_s + delay + 0.6) / dt)
            for i in range(1, ticks + 1):
                t = i * dt
                u = np.clip((t - delay) / move_s, 0, 1)
                data.ctrl[aids] = start + (goal - start) * u**3 * (
                    10 - 15 * u + 6 * u**2
                )
                mj.mj_step(model, data)
                mj.mj_forward(model, data)
                check_contacts(model, data, allowed_pairs)
                if (
                    not np.isfinite(data.qpos).all()
                    or np.any(data.qpos[qids] < limits[:, 0] - 0.005)
                    or np.any(data.qpos[qids] > limits[:, 1] + 0.005)
                ):
                    raise Rejected("Simulated joint outside calibrated bounds")
                if i % 8 == 0 or i == ticks:
                    path.append(
                        dict(
                            **({"state_qpos": data.qpos.tolist()} if has_mock else {}),
                            jaw_rad=float(data.joint("arm_gripper").qpos[0]),
                            t=t,
                            q=data.qpos[qids].tolist(),
                            xyz=data.site_xpos[tcp].tolist(),
                        )
                    )
                if i % 30 == 0 or i == ticks:
                    frames.append(frame())
            error = np.linalg.norm(data.site_xpos[tcp] - target)
            if error > TOOL_M or np.max(np.abs(goal - data.qpos[qids])) > 0.04:
                raise Rejected(f"Settling failed at {target}, tool error {error:.4f} m")
            traces.append(path)
            steps.append(
                {
                    "arms": {
                        "arm": {
                            "goal": {"kind": "joints", "joints": goal.tolist()},
                            "at_seconds": float(move_s),
                            "max_joint_speed": SPEED,
                        }
                    }
                }
            )
    sequence = ActionSequenceRequest.model_validate({"steps": steps})
    frames[0].save(
        out / "trajectory.gif",
        save_all=True,
        append_images=frames[1:],
        duration=150,
        loop=0,
    )
    return sequence, traces
