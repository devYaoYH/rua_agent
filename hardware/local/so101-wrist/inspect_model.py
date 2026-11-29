"""Inspect the calibrated SO-101 model locally; no physical robot commands."""
import json
from pathlib import Path
import sys
import tomllib

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
FIXTURE = ROOT / "vendor/rua/examples/mujoco_sim"
sys.path.insert(0, str(FIXTURE))
sys.path.insert(0, str(ROOT / ".agents/skills/motion-planning/scripts"))
from mujoco_runtime import mujoco as mj
from so101_model import simulated_arm_model
import motion_planner as mp

OUT = Path(__file__).resolve().parent
config = json.loads((OUT / "arm-native.json").read_text())
state = json.loads((OUT / "station-before-handeye.json").read_text())["arms"][0]
model_path, camera_frame = simulated_arm_model(Path(config["urdf"]))
description = mp.describe_robot(str(model_path))
print(description["summary_text"], flush=True)
model = mj.MjModel.from_xml_path(str(model_path))
data = mj.MjData(model)
print("Joints:", [model.joint(i).name for i in range(model.njnt)])
print("Sites:", [model.site(i).name for i in range(model.nsite)])
for name, value in zip(config["station"]["joint_names"], state["measured_joints"], strict=True):
    data.joint(name).qpos = value
setup = tomllib.loads((ROOT / "so101-5B7B015191-calibration-20261129-125120/arms/5B7B015191/setup.toml").read_text())["gripper"]
jaw = setup["closed_position_radians"] + state["gripper_opening"] * (setup["open_position_radians"] - setup["closed_position_radians"])
data.joint("gripper").qpos = jaw
mj.mj_forward(model, data)
print("Model:", model_path)
print("Camera board frame:", camera_frame)
print("Camera board position:", data.body(camera_frame).xpos)
print("Model sites:", {model.site(i).name: data.site(model.site(i).name).xpos.tolist() for i in range(model.nsite)})
print("Native measured tool:", state["tool"]["position"])
print("Native gripper config:", config["gripper"])
print("Motion planner arms:", description["arms"])
planner = mp.RobotArmPlanner(str(model_path), arm="arm", gripper_cmd=.5)
print("Planner fields:", list(vars(planner)))
print("Planner frame:", planner.gripper_frame_info(.5))
planner.q_min = np.asarray(config["lower_limits"])
planner.q_max = np.asarray(config["upper_limits"])
grip_range = planner.mj_model.actuator("gripper").ctrlrange
grip_cmd = float((grip_range[1] - jaw) / (grip_range[1] - grip_range[0]))
planner.set_gripper_opening(grip_cmd)
scene = mp.Scene3D()
scene.add_aligned_box("table", [0.2, 0, -.025], [.8, .8, .025], group="table")
q0 = np.array(state["measured_joints"])
print("Initial collision check:", planner.check_arm_config(scene, q0))
for label, delta in [
    ("flex up 0.1", [0,0,0,-.1,0]),
    ("shoulder lift 0.1", [0,.1,0,0,0]),
    ("elbow unfold 0.1", [0,0,-.1,0,0]),
    ("combined lift", [0,.1,-.1,-.1,0]),
]:
    q = q0 + delta
    xyz, _ = planner.fk(q)
    check = planner.check_arm_config(scene, q)
    print(label, "q", q.tolist(), "tool", xyz.tolist(), "clearance", check)
(OUT / "model-description.json").write_text(json.dumps(description, indent=2, default=str))
