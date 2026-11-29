# Photo to rehearsed SO-101 motion

## Run an episode

1. Run `make agent-setup` from the project root. Setup uses the upstream wheel's locked MuJoCo version, exposes the pinned DeepMind plugin in `.agents/plugins/robotics` and its skills plus the wheel's seven MuJoCo skills in `.agents/skills/`. `make agent-smoke` drops a box onto a plane with `mujoco.rollout`, renders a JPEG, then rehearses a synthetic arm reach. Use the completion message for the episode path.
2. Set `GEMINI_API_KEY` in the shell or private project `.env`. The application calls the hosted Interactions API using `google-genai`, `agent="antigravity-preview-09-2026"`, and `environment="remote"`. It sends the selected camera images, measured scene dimensions if supplied, the task, tool position and the relevant DeepMind skill text. The scene and motion-planning turns return JSON. All compilation, physics, drift checks and hardware control run locally. Local Antigravity IDE/CLI OAuth is a separate optional workflow. [Hosted API](https://ai.google.dev/gemini-api/docs/antigravity-agent) · [Robotics plugin](https://github.com/google-deepmind/robotics-antigravity-plugin)
3. Start your calibrated physical station on loopback port 8792 using the [hardware guide](../hardware/README.md). For a direct camera, identify the USB **video** capture index and use `--camera usb:INDEX`. This path continually drains the camera and timestamps frames on receipt. For a timestamped camera published by RUA, use its station name, such as `wrist`; configure RUA camera publication for that mode. Verify the feed identity after reconnecting a USB camera. [Station camera setup](https://github.com/Hebbian-Robotics/rua/blob/84f219aa6cd8033a4a15bf177cb12044171fc0b6/docs/cameras.md)
4. Use `make agent-listen CAMERA=usb:0 OVERVIEW_CAMERA=usb:1` for a paired capture (or omit the overview for one camera) with the appropriate camera index to capture physical feedback and reconstruct a scene. Add `SURVEY=hardware/local/workspace.json` for a measured scene. The listener builds the MuJoCo scene, then prompts for a goal. Try “Move the tool 20 mm left, keeping its height and forward position.” It starts a new capture after each request; a blank goal exits. Pass `--goal "…"` to `python -m application.workflow` for a single request. Linux offscreen rendering can use `MUJOCO_GL=egl` or `osmesa` with the corresponding system backend installed.
5. Open `review.html` in the printed episode directory. Review the source photos, two angles of the reconstructed scene, and the synchronized overview/wrist MP4. The wrist panel projects the next tool target and scene landmarks, including visibility. Scrub the video to inspect a waypoint. `waypoints.json` contains the simulated time, joints, tool pose, landmark pixels and settled checkpoints. Calibrated wrist episodes include native sensor pixels alongside display pixels. `scene.mjb` loads with `mujoco.MjModel.from_binary_path`. `trace.json` stores time, five measured simulated joints and the tool position per sample for each move. `sequence.json` contains native RUA timed joint goals. `submission.json` is written only after all steps pass. It binds the episode files and records the drift tolerances. Treat the episode directory as trusted local data; the hashes detect edits made after rehearsal.

## Planning scope

The first controller handles free-space **position** goals, with a fixed jaw opening and static oriented boxes and open trays. An open tray has a floor and four walls. A stationary scoop can have separate head and handle proxies. For each candidate it solves positional IK, runs speed-limited minimum-jerk joint references through MuJoCo dynamics with modeled actuator delay, checks contacts at every integration step and measures settling. Obstacle boxes have 10 mm of padding per face. A failed candidate returns a diagnostic to the agent for up to two revisions. Fixed-grip grasps, pushing, payloads, moving obstacles and orientation-constrained motions require additional task models. The physical RUA station generates its own timing for each rehearsed joint goal.

## Review a saved photo or reuse a reconstruction

The following commands run from the project root. Set `EPISODE` to the directory printed by the planner. A saved overview uses an illustrative start pose. The scene, compiled model and two-angle preview survive a rejected route so a reviewer can inspect the objects and the reported collision.

```sh
.venv/bin/python -m application.workflow --scene-photo test_scene.jpg --goal "Move the tool 15 mm left"
.venv/bin/python -m application.workflow --reuse-scene "$EPISODE" --goal "Move the tool 10 mm up"
.venv/bin/mjpython -m simulation.view_scene "$EPISODE"
```

The viewer command uses `mjpython` on macOS. On Linux use the environment's Python with a display. Reuse restores the saved initial pose in a fresh simulation and verifies the reconstruction hashes. The hardware capture's original timestamp and calibration still govern eligibility.

## Measure the workspace

For a new scene, omit `--survey` to build an exploratory model directly from an overview photo or from the live wrist and overview images. Objects may change between episodes. This path currently estimates positions and sizes from the images. The local metric stereo routine uses surveyed tags.

The calibration board is reusable across scenes. Lens parameters belong to a camera at a given focus and resolution. The wrist-to-tool transform belongs to its mount, and the overview-to-base transform belongs to the relative placement of the overview camera and arm base. Recheck the affected transform when that placement changes. Individual object tags on the second printout serve the surveyed wrist-monitoring workflow described below.

An unsurveyed single photo supports exploratory simulation. Physical submission requires a survey in the robot base frame, with table height, full box dimensions, positions and a camera drift reference. The agent must identify the same obstacles, agree with measurements within 5 mm and report no unresolved uncertainty. Check the scene and camera coverage at the actual bench.

For a **fixed overview camera**, this illustrative survey shows the file shape. Replace all values with measurements. Select a normalized `[left,top,right,bottom]` ROI containing the stationary objects relevant to the motion and outside the arm's sweep. Changes outside that ROI are only checked at the starting pose through the whole-frame comparison.

```json
{
  "camera": "overhead",
  "mount": "fixed",
  "table_z_m": 0.0,
  "obstacles": [{"name": "block", "center_m": [0.25, 0.12, 0.025], "size_m": [0.05, 0.05, 0.05]}],
  "watch_roi": [0.52, 0.18, 0.94, 0.85]
}
```

For your **moving wrist camera**, select `"mount": "wrist"` and the camera's actual name. Supply a `wrist` object with the following measured fields. The servo calibration provides the joint mapping. The optical parameters and fiducial positions are additional bench measurements.

| Field | Units and convention |
| --- | --- |
| `image_size`, `focal_px`, `principal_px` | Width/height, fx/fy and cx/cy in pixels at the capture resolution |
| `distortion` | OpenCV k1, k2, p1, p2, k3 |
| `camera_in_tool_m`, `camera_to_tool_rotvec` | Camera origin in the RUA tool frame in metres and Rodrigues rotation vector in radians mapping OpenCV camera axes into the tool frame |
| `markers` | Array with integer `id`, `attached_to` and `corners_m`. Use OpenCV DICT_4X4_50 IDs. Measure the four marker corners in the base frame in marker top-left, top-right, bottom-right, bottom-left order. Attach one or more to the table and to each surveyed obstacle, and keep them visible along the planned route. |

For stereo, add an `overview` object with `camera`, `image_size`, `focal_px`, `principal_px`, `distortion`, `camera_in_base_m` and `camera_to_base_rotvec`. The latter two describe the fixed OpenCV camera in the arm base frame. The primary camera is the wrist. Both images and the measured pose must agree within 120 ms. The local process triangulates the four corners of each common surveyed tag, checks parallax and reprojection, and uses translations relative to the survey to locate the tagged objects. It preserves the measured object dimensions. Both images can also provide visual context without a stereo survey. An active multi-pose wrist scan would require a separate capture routine.

A calibrated wrist view checks observed marker corners against projections from measured arm pose and the saved planned view at matched joint/tool progress. Lost markers, ambiguous IDs, frame/pose skew over 120 ms or a corner residual over 6 pixels end the motion. These visual checks detect changes in observed landmarks or in the fixed ROI. Occlusions, newly introduced unmarked objects, and regions outside the field of view limit detection.

## Inspect, preflight and execute

Set `EPISODE` to the printed directory. These are separate local invocations. The planning listener has no hardware execution tool.

```sh
.venv/bin/python -m hardware.execute inspect "$EPISODE"
.venv/bin/python -m hardware.execute preflight "$EPISODE"
.venv/bin/python -m hardware.execute execute "$EPISODE"
```

`inspect` checks file integrity and sequence/trace consistency offline. `preflight` requires a physical episode less than 15 minutes old, the matching calibration, a matched scene, an enabled stationary arm holding the start pose, current feedback and a fresh matching camera view. Enable the supported arm deliberately with RUA before that check. The real station compiles the source and must match its configuration identity at capture.

`execute` repeats preflight under a lease and admits one step at a time. It checks the current start, forward progression inside the simulated joint/tool path, jaw position, joint speeds, camera freshness, scene drift, revision and step deadline. The starter tolerances are **0.035 rad** at a settled start/end, **0.06 rad** on the joint path, **12 mm** tool deviation and **0.035** normalized jaw opening. The fixed-camera test rejects a maximum local tile mean change above 0.10 on a 0–1 intensity scale. These are engineering defaults awaiting measurements on this arm.

On an in-flight deviation, lost telemetry, timeout or cancellation, the harness requests a RUA stop and checks the response. A broken connection can prevent stop confirmation; keep the physical cutoff accessible. A submission is single-use from the first execution attempt. Recapture and replan after an interrupted run. Each successful physical step leaves its native command record in the episode directory. A failed execution writes the step index, time and cause to `hardware-interruption.json`.

## Drift replay and replanning

The execute harness records timestamped JPEGs, arm poses and joints during each move. The offline audit matches each sample to forward progress in its simulated path and compares observed wrist marker corners to interpolated sensor pixels from the reviewed film. A fixed-camera episode replays its surveyed ROI check. All image checks use local OpenCV or pixel differences. The audit reports the number of frames checked, completed moves and any violations.

```sh
.venv/bin/python -m hardware.execute audit "$EPISODE"
.venv/bin/python -m application.workflow --replan "$EPISODE"
```

For automatic handoff, use `hardware.execute execute "$EPISODE" --replan-on-drift` at the initial deployment. A failed preflight or interrupted move writes a replanning request. After an in-flight fault, a confirmed RUA stop and lease release precede recapture. The planner receives the original request, absolute targets, completed moves and failure detail. A replacement gets its own review directory and requires a separate execution command. An unconfirmed stop requires operator recovery.
