"""Use visible ArUco corners to aim the nominal wrist model; no robot commands."""
import json
from pathlib import Path
import sys

import cv2
import numpy as np

ROOT=Path(__file__).resolve().parents[3]
OUT=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT))
sys.path.insert(0,str(ROOT/"vendor/rua/examples/mujoco_sim"))
sys.path.insert(0,str(ROOT/".agents/skills/motion-planning/scripts"))
from so101_model import simulated_arm_model
import motion_planner as mp
from hardware.calibrate_wrist import board_spec,make_board,DEFAULT_BOARD,transform

config=json.loads((OUT/"arm-native.json").read_text())
stage=json.loads((OUT/"stage-first-hover-result.json").read_text())
actual=stage["actual_lift"]
q=np.array(actual["measured_joints"])
centre=np.array(json.loads((OUT/"first-hover-plan.json").read_text())["goal_joints"])
park=np.array(json.loads((OUT/"first-hover-plan.json").read_text())["start_joints"])
path,camera_frame=simulated_arm_model(Path(config["urdf"]))
p=mp.RobotArmPlanner(str(path),arm="arm",gripper_cmd=.7)
p.q_min=np.array(config["lower_limits"])
p.q_max=np.array(config["upper_limits"])
lens=json.loads((OUT/"intrinsics.json").read_text())
k=np.array(lens["K"]); d=np.array(lens["D"])
board=make_board(board_spec(DEFAULT_BOARD))
image=cv2.imread(str(OUT/"stage-first-hover.jpg"))
cs,ids,_=cv2.aruco.ArucoDetector(board.getDictionary()).detectMarkers(image)
if ids is None or len(ids)<3:
 raise SystemExit("Need at least three visible markers to seed board aim")
objects={int(i):o for i,o in zip(board.getIds().reshape(-1),board.getObjPoints())}
obj=np.concatenate([objects[int(i)] for i in ids.reshape(-1) if int(i) in objects]).astype(np.float32)
pix=np.concatenate([c.reshape(4,2) for i,c in zip(ids.reshape(-1),cs) if int(i) in objects]).astype(np.float32)
ok,r,t=cv2.solvePnP(obj,pix,k,d)
if not ok: raise SystemExit("Board pose seed failed")
camera_board=transform(cv2.Rodrigues(r)[0],t)
def camera(q):
 p.fk(q)
 body=p.mj_data.body(camera_frame)
 rot=body.xmat.reshape(3,3).copy()
 return transform(rot,body.xpos+rot@[0,0,.016])
base_board=camera(q)@camera_board
scene=mp.Scene3D()
scene.add_aligned_box("worktable",[.55,0,-.025],[.44,.8,.025],group="table")
points=board.getChessboardCorners()
rows=[]
for pan in np.linspace(-.30,.30,13):
 for flex in np.linspace(-.65,.10,16):
  candidate=centre+np.array([pan,0,0,flex,0])
  if min(np.minimum(candidate-p.q_min,p.q_max-candidate))<np.deg2rad(5): continue
  check=p.check_arm_config(scene,candidate)
  if not check["valid"] or check["min_clearance_m"]<.015: continue
  c_b=np.linalg.inv(camera(candidate))@base_board
  if c_b[2,3]<=.05: continue
  projected=cv2.projectPoints(points,cv2.Rodrigues(c_b[:3,:3])[0],c_b[:3,3],k,d)[0].reshape(-1,2)
  center=projected.mean(0)
  outside=np.maximum(35-projected,0)+np.maximum(projected-[1245,685],0)
  score=np.linalg.norm((center-[640,330])/[640,360])+np.linalg.norm(outside)/500+.03*np.linalg.norm(candidate-centre)
  rows.append((score,candidate,center,projected,check))
rows.sort(key=lambda a:a[0])
if not rows: raise SystemExit("No bounded board-view candidate")
score,goal,center,projected,check=rows[0]
for u in np.linspace(0,1,101):
 test=centre+(goal-centre)*u
 ch=p.check_arm_config(scene,test)
 if not ch["valid"] or ch["min_clearance_m"]<.015: raise SystemExit(f"Aim path rejected: {ch}")
plan=dict(start_joints=park.tolist(),goal_joints=goal.tolist(),waypoints=[centre.tolist(),goal.tolist()],
          jaw_fraction=stage["actual_before"]["gripper_opening"],max_joint_speed=.15,
          nominal_board_seed=base_board.tolist(),predicted_center_px=center.tolist(),
          predicted_corner_bounds=[projected.min(0).tolist(),projected.max(0).tolist()])
(OUT/"board-aim-plan.json").write_text(json.dumps(plan,indent=2)+"\n")
print(json.dumps(dict(visible_markers=len(ids),goal=goal.tolist(),center=center.tolist(),bounds=plan["predicted_corner_bounds"],board_seed=base_board[:3,3].tolist()),indent=2))
