"""Prepare bounded calibration targets around the already executed viewing pose."""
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
aim=json.loads((OUT/"board-aim-plan.json").read_text())
path,_=simulated_arm_model(Path(c["urdf"]))
p=mp.RobotArmPlanner(str(path),arm="arm",gripper_cmd=.7)
p.q_min=np.array(c["lower_limits"])
p.q_max=np.array(c["upper_limits"])
scene=mp.Scene3D()
scene.add_aligned_box("worktable",[.55,0,-.025],[.44,.8,.025],group="table")
centre=np.array(aim["goal_joints"])
deltas=np.array([
 [0,0,0,0,0],[.12,0,0,0,0],[-.12,0,0,0,0],
 [0,0,0,0,.30],[0,0,0,0,-.30],
 [0,-.12,0,0,0],[0,.12,0,0,0],[0,0,-.10,0,0],[0,0,.10,0,0],
 [0,0,0,-.12,0],[0,0,0,.12,0],
 [.10,0,0,0,.22],[-.10,0,0,0,-.22],
 [0,-.08,0,0,.20],[0,.08,0,0,-.20],
 [-.08,0,-.08,0,0],[.08,0,.08,0,0],
 [0,0,0,-.10,-.20],[0,0,0,.10,.20],
 [0,-.08,.06,0,0],[0,.08,-.06,0,0],
 [.14,0,0,0,-.25],[-.14,0,0,0,.25],
 [0,-.10,0,.08,0],[0,.10,0,-.08,0],
])
training=centre+deltas
rng=np.random.default_rng(329)
validation=[]
while len(validation)<6:
 candidate=centre+rng.uniform(-1,1,5)*[.10,.09,.08,.09,.22]
 if min(np.max(abs(candidate-t)) for t in list(training)+validation)<.045: continue
 validation.append(candidate)
all_targets=list(training)+validation
clearance=[]
for target in all_targets:
 if np.min(np.minimum(target-p.q_min,p.q_max-target))<np.deg2rad(5): raise SystemExit("Joint margin violation")
 for u in np.linspace(0,1,25):
  q=centre+(target-centre)*u
  check=p.check_arm_config(scene,q)
  if not check["valid"] or check["min_clearance_m"]<.015: raise SystemExit(f"Rejected path: {check}")
  clearance.append(float(check["min_clearance_m"]))
plan=dict(park=aim["start_joints"],transit=aim["waypoints"][0],centre=centre.tolist(),
          jaw_fraction=aim["jaw_fraction"],max_joint_speed=.15,
          handeye=training.tolist(),validation=[q.tolist() for q in validation],
          minimum_workspace_clearance_m=min(clearance))
(OUT/"calibration-motion-plan.json").write_text(json.dumps(plan,indent=2)+"\n")
print(f"Prepared {len(training)} training and {len(validation)} held-out targets; joint margins >=5 deg; min workspace clearance {min(clearance)*1000:.1f} mm")
