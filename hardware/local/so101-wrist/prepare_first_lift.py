"""Plan a small free-space lift with the calibrated SO-101 geometry; no hardware."""
import json
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
OUT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / "vendor/rua/examples/mujoco_sim"))
sys.path.insert(0, str(ROOT / ".agents/skills/motion-planning/scripts"))
from mujoco_runtime import mujoco as mj
from so101_model import simulated_arm_model
import motion_planner as mp

config = json.loads((OUT / "arm-native.json").read_text())
state = json.loads((OUT / "station-before-handeye.json").read_text())["arms"][0]
model_path, _ = simulated_arm_model(Path(config["urdf"]))
planner = mp.RobotArmPlanner(str(model_path), arm="arm", gripper_cmd=.5)
planner.q_min = np.asarray(config["lower_limits"])
planner.q_max = np.asarray(config["upper_limits"])
for name, low, high in zip(planner.joint_names, planner.q_min, planner.q_max, strict=True):
    planner.mj_model.joint(name).range = [low, high]
    planner.mj_model.actuator(name).ctrlrange = [low, high]
gripper = config["gripper"]
jaw = gripper["closed_radians"] + state["gripper_opening"] * (gripper["open_radians"] - gripper["closed_radians"])
grip_range = planner.mj_model.actuator("gripper").ctrlrange
planner.set_gripper_opening(float((grip_range[1]-jaw) / (grip_range[1]-grip_range[0])))
q0 = np.asarray(state["measured_joints"])
goal = q0 + [0,0,-.20,-.10,0]
scene = mp.Scene3D()
# The static mounting foot rests on the table. Check the moving workspace in
# front of that foot here; RUA's full table guard remains active for execution.
scene.add_aligned_box("worktable", [.55,0,-.025], [.44,.8,.025], group="table")
checks=[]
for u in np.linspace(0,1,101):
    q=q0+(goal-q0)*u
    check=planner.check_arm_config(scene,q)
    if not check["valid"]:
        raise SystemExit(f"Rejected at {u}: {check}")
    xyz,_=planner.fk(q)
    checks.append(dict(u=float(u),tool=xyz.tolist(),clearance=float(check["min_clearance_m"])))
if np.min(np.diff([p["tool"][2] for p in checks])) < -1e-6:
    raise SystemExit("Lift is not monotonically upward")
result=planner.plan_arm(scene,q0,goal,max_joint_vel_rad_s=.15,control_dt_s=.04,safety_margin_m=.005)
if not result["solved"]:
    raise SystemExit(f"No safe path: {result}")
trajectory=np.asarray(result["q_trajectory"])
report=dict(start_joints=q0.tolist(),goal_joints=goal.tolist(),
            start_tool=checks[0]["tool"],goal_tool=checks[-1]["tool"],
            jaw_fraction=state["gripper_opening"],max_joint_speed=.15,
            minimum_workspace_clearance_m=min(p["clearance"] for p in checks),
            q_trajectory=trajectory.tolist(),checks=checks)
(OUT / "first-lift-plan.json").write_text(json.dumps(report,indent=2)+"\n")
print(json.dumps({k:v for k,v in report.items() if k not in ('q_trajectory','checks')},indent=2))
print("Trajectory samples:",len(trajectory))
