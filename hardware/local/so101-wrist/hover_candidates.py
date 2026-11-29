"""Evaluate calibration hover candidates without robot commands."""
import json
from pathlib import Path
import sys

import numpy as np

ROOT=Path(__file__).resolve().parents[3]
OUT=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT/"vendor/rua/examples/mujoco_sim"))
sys.path.insert(0,str(ROOT/".agents/skills/motion-planning/scripts"))
from so101_model import simulated_arm_model
import motion_planner as mp

c=json.loads((OUT/"arm-native.json").read_text())
s=json.loads((OUT/"station-before-handeye.json").read_text())["arms"][0]
path,_=simulated_arm_model(Path(c["urdf"]))
p=mp.RobotArmPlanner(str(path),arm="arm",gripper_cmd=.7)
p.q_min=np.array(c["lower_limits"])
p.q_max=np.array(c["upper_limits"])
scene=mp.Scene3D()
scene.add_aligned_box("worktable",[.55,0,-.025],[.44,.8,.025],group="table")
q0=np.array(s["measured_joints"])
rows=[]
for shift in [[0,.35,-.40,-.10,0],[0,.4,-.5,-.1,0],[0,.55,-.5,-.263,0],[0,.6,-.6,-.30,0]]:
 q=q0+shift
 xyz,r=p.fk(q)
 check=p.check_arm_config(scene,q)
 rows.append(dict(q=q.tolist(),tool=xyz.tolist(),valid=check["valid"],clearance=check["min_clearance_m"],margin_deg=np.rad2deg(np.minimum(q-p.q_min,p.q_max-q)).tolist()))
print(json.dumps(rows,indent=2))
(OUT/"hover-candidates.json").write_text(json.dumps(rows,indent=2)+"\n")
goal=np.asarray(rows[-1]["q"])
checks=[]
for u in np.linspace(0,1,101):
 q=q0+(goal-q0)*u
 check=p.check_arm_config(scene,q)
 if not check["valid"]:
  raise SystemExit(f"Rejected hover path: {check}")
 xyz,_=p.fk(q)
 checks.append(dict(tool=xyz.tolist(),clearance=check["min_clearance_m"]))
if np.min(np.diff([v["tool"][2] for v in checks])) < -1e-6:
 raise SystemExit("Hover entry is not monotonically upward")
plan=dict(start_joints=q0.tolist(),goal_joints=goal.tolist(),jaw_fraction=s["gripper_opening"],
          start_tool=checks[0]["tool"],goal_tool=checks[-1]["tool"],max_joint_speed=.15,
          minimum_workspace_clearance_m=min(v["clearance"] for v in checks))
(OUT/"first-hover-plan.json").write_text(json.dumps(plan,indent=2)+"\n")
print("Saved checked first-hover-plan.json")
