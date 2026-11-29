"""Compose today's reusable meshes into a calibrated, simulation-only SO-101 workspace."""

import io
import math
import tempfile
import time
import xml.etree.ElementTree as ET
from pathlib import Path

from PIL import Image

from application.contracts import (
    ROOT,
    Capture,
    Reconstruction,
    calibrated_config,
    calibration,
    digest,
    save,
)
from simulation.agent_rollout import (
    build_scene,
    ArmConfig,
    MujocoSettings,
    initialize,
    mj,
)
from simulation.launch import FIXTURE

ASSETS = ROOT / "experiments/scene-modeling-pilot"
OBJECTS = [
    dict(
        name="litter_tray",
        kind="open_tray",
        center_m=[0.47, -0.10, 0.039],
        size_m=[0.258, 0.223, 0.078],
        wall_m=0.003,
        yaw_rad=0,
    ),
    dict(
        name="litter_scoop",
        center_m=[0.37, 0.16, 0.010],
        size_m=[0.305, 0.108, 0.020],
        yaw_rad=0,
    ),
]


def build_mock():
    scene = Reconstruction(table_z_m=0, obstacles=OBJECTS, uncertainties=[])
    capture = Capture(
        source="fixture",
        camera="synthetic-wrist",
        robot="so101-mujoco",
        captured_s=time.time(),
        joints=[0, -0.9, 0.9, 0.3, 0],
        jaw=0.35,
        tool_m=[0, 0, 0],
        config_sha256=digest(calibrated_config().read_bytes()),
        calibration_sha256=calibration()[1],
    )
    tree = ET.parse(FIXTURE / "environment.xml")
    root = tree.getroot()
    assets = root.find("asset")
    if assets is None:
        assets = ET.SubElement(root, "asset")
    defaults = root.find("default")
    if defaults is None:
        defaults = ET.SubElement(root, "default")
    world = root.find("worldbody")
    for obj in scene.obstacles:
        package = ASSETS / obj.name
        if not (package / "model.xml").is_file():
            raise ValueError(f"Missing mock asset {package / 'model.xml'}")
        asset = ET.parse(package / "model.xml").getroot()
        prefix = "demo_" + obj.name + "_"
        for element in asset.iter():
            for key in ("name", "class", "mesh", "material", "texture"):
                if key in element.attrib:
                    element.set(key, prefix + element.get(key))
        for node in asset.find("asset"):
            if "file" in node.attrib:
                subdir = "meshes" if node.tag == "mesh" else "textures"
                node.set("file", str(package / subdir / node.get("file")))
            assets.append(node)
        for node in asset.find("default"):
            defaults.append(node)
        body = asset.find("worldbody/body")
        # Assets use a bottom-based origin. Descriptor centers label their bounding volumes.
        center = obj.center_m
        body.set("pos", f"{center[0]} {center[1]} 0")
        body.set("quat", f"{math.cos(obj.yaw_rad / 2)} 0 0 {math.sin(obj.yaw_rad / 2)}")
        if obj.name == "litter_scoop":
            ET.SubElement(body, "freejoint", name="demo_scoop_free")
        world.append(body)
    equality = ET.SubElement(root, "equality")
    ET.SubElement(
        equality,
        "weld",
        name="demo_grasp",
        body1="arm_gripper_link",
        body2="demo_litter_scoop_litter_scoop",
        active="false",
        solref=".02 1",
    )
    config = ArmConfig.model_validate_json(calibrated_config().read_bytes())
    with tempfile.TemporaryDirectory() as tmp:
        environment = Path(tmp) / "mock.xml"
        tree.write(environment)
        model, data = build_scene(
            {"arm": config}, MujocoSettings(environment=environment)
        )
    initialize(model, data, capture)
    tool = data.site("arm_gripper_frame")
    quat = [0.0] * 4
    import numpy as np

    quaternion = np.empty(4)
    mj.mju_mat2Quat(quaternion, tool.xmat)
    quat = tuple(float(v) for v in (*quaternion[1:], quaternion[0]))
    capture = capture.model_copy(
        update={"tool_m": tuple(tool.xpos), "tool_quaternion": quat}
    )
    return model, data, capture, scene


def save_capture(out, model, data, capture, scene):
    from robotics_tools.operations import CAPTURE_FILES, seal

    scene = scene.model_copy(deep=True)
    for obj in scene.obstacles:
        if obj.name == "litter_scoop":
            body = data.body("demo_litter_scoop_litter_scoop")
            obj.center_m = tuple(float(v) for v in body.xpos + [0.0, 0.0, 0.010])
    save(out / "capture.json", capture)
    save(out / "fixture-scene.json", scene)
    save(
        out / "assets.json",
        {
            "source": "Local Blender modelling pilot",
            "mode": "simulation",
            "objects": [obj.model_dump(mode="json") for obj in scene.obstacles],
            "placement": "Configured mock workspace. Object placement is illustrative.",
        },
    )
    free = model.joint("demo_scoop_free").qposadr[0]
    model.qpos0[free : free + 7] = data.qpos[free : free + 7]
    model.eq_active0[:] = data.eq_active
    mj.mj_saveModel(model, str(out / "mock-scene.mjb"))
    view = mj.MjvCamera()
    view.lookat[:] = [0.22, 0.015, 0.11]
    view.distance, view.azimuth, view.elevation = 0.95, 130, -30
    model.vis.global_.offwidth = max(960, model.vis.global_.offwidth)
    model.vis.global_.offheight = max(640, model.vis.global_.offheight)
    with mj.Renderer(model, 640, 960) as renderer:
        for name, camera in (("overview.jpg", view), ("photo.jpg", "arm_wrist")):
            renderer.update_scene(data, camera=camera)
            contents = io.BytesIO()
            Image.fromarray(renderer.render()).save(contents, format="JPEG", quality=90)
            (out / name).write_bytes(contents.getvalue())
    seal(out, "capture-manifest.json", CAPTURE_FILES)


def capture_mock():
    from robotics_tools.operations import new_episode, describe

    model, data, capture, scene = build_mock()
    out = new_episode("mock-capture")
    save_capture(out, model, data, capture, scene)
    return describe(out)


def contact_pairs(model, data):
    scoop = mj.mj_name2id(model, mj.mjtObj.mjOBJ_BODY, "demo_litter_scoop_litter_scoop")
    if scoop < 0:
        return set()
    pairs = {frozenset((0, scoop))}
    grasp = mj.mj_name2id(model, mj.mjtObj.mjOBJ_EQUALITY, "demo_grasp")
    if grasp >= 0 and data.eq_active[grasp]:
        for name in ("arm_gripper_link", "arm_moving_jaw_so101_v1_link"):
            pairs.add(frozenset((model.body(name).id, scoop)))
    return pairs
