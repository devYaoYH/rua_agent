# RUA Agent

**Final submission video:** [Watch the RUA Agent demo on YouTube](https://youtu.be/SSWAS4R0EZw).

Camera-guided planning and MuJoCo rehearsal for an SO-101 arm with a soft gripper and wrist camera. Google's hosted Antigravity agent reconstructs a tabletop scene and proposes a route. Local code simulates the motion, exports a structured RUA action sequence, and checks live feedback during supervised physical execution.

The current controller supports free-space tool-position goals with a fixed jaw opening and static oriented boxes and open trays. Grasping, pushing, payloads, moving obstacles and orientation-constrained goals require additional task models.

## Live wrist controls

With the physical station running on the robot host, start the console there:

```sh
.venv/bin/python -m web_controls --wrist-control hardware --port 8788
```

Open `http://127.0.0.1:8788/`. The page shows the calibrated wrist feed and measured tool coordinates. Choose **Enable & take control**. Hold an arrow to move the tool in the wrist image plane and release to stop. **+Z / −Z** uses the arm base's vertical axis. **CW / CCW** rolls the wrist continuously as viewed looking through the camera. **Stop motion** or Escape sends a RUA stop-and-hold request. Browser renewals keep one native RUA stream active. Release, focus loss, expired renewals or stale camera feedback trigger a stop. Local IK, joint limits and station identity are checked. The operator monitors the workspace during manual jogging. The reviewed trajectory drift monitor applies to planned submissions.

For remote operation, forward the console over SSH from the operator's computer and open the same loopback URL there. Substitute the SSH login for the computer attached to the arm.

```sh
ssh -N -L 8788:127.0.0.1:8788 user@robot-host
```

For a simulated console, use `--station http://127.0.0.1:8892 --wrist-control simulation --port 8789` with the existing RUA MuJoCo station and plant.

## Agent workflow

```mermaid
flowchart TD
    A["Capture physical setup<br/>Wrist and overview images plus arm state"] --> B["Hosted Antigravity agent<br/>Reconstruct scene from images and survey"]
    B --> C["Build local MuJoCo scene<br/>Calibrated SO-101, table and object geometry"]
    C --> D["Listen for user request<br/>Typed goal in terminal"]
    D --> E["Hosted Antigravity agent<br/>Propose ordered tool positions"]
    E --> F["Local MuJoCo rehearsal<br/>IK, dynamics, contacts and settling"]
    F --> G{"Candidate passes?"}
    G -- "Failure feedback, up to two revisions" --> E
    G -- Yes --> H["Save episode for review<br/>3D model, dual-view film, waypoint references and RUA JSON"]
    H --> I["Local execution harness<br/>Inspect, preflight and execute"]
    I --> J["Physical SO-101<br/>RUA station and Feetech servos"]
    J -- "Drift, stop confirmed, fresh capture" --> A
```

The application uses `google-genai` with `agent="antigravity-preview-09-2026"` and `environment="remote"`. Scene and route requests send the photo, task context, an output schema and relevant DeepMind robotics skill text. Workspace measurements anchor the scene when supplied. Scene construction, physics and hardware control run locally. The listener captures a new episode for each request. [Agent adapter](application/agent.py) · [Workflow implementation](application/workflow.py)

For each route, the local planner solves positional IK and runs speed-limited minimum-jerk joint references through MuJoCo with modeled actuator delay. It pads each obstacle face by 10 mm, checks contacts at every integration step, and measures settling. Rejected candidates return diagnostics to Antigravity for up to three total attempts. Accepted goals become native RUA timed joint steps. The physical RUA station compiles those steps against its configuration and generates its own trajectory timing. [Simulation implementation](simulation/agent_rollout.py)

## Physical execution and drift detection

```mermaid
flowchart TD
    A["Reviewed episode"] --> B["Preflight<br/>File hashes, calibration and controller identity<br/>Capture age, surveyed scene and start pose"]
    B --> C{"Checks pass?"}
    C -- No --> R["Reject episode<br/>Recapture and replan"]
    C -- Yes --> D["Acquire RUA lease<br/>Compile and execute one step"]
    D --> E["Monitor feedback<br/>Joint and tool path, jaw and speeds<br/>Camera freshness, scene drift and deadline"]
    E --> F{"Within bounds?"}
    F -- No --> S["Request RUA stop<br/>Record interruption"]
    F -- Yes --> G{"Step complete?"}
    G -- No --> E
    G -- "More steps" --> D
    G -- "All steps complete" --> H["Save physical execution records"]
```

The harness repeats preflight under a control lease, compares physical progress with the simulated joint and tool path, and checks each settled endpoint. A deviation, telemetry failure, timeout or cancellation triggers a stop request. Each episode becomes single-use at the first execution attempt. File hashes detect edits to a trusted local episode after rehearsal. A lost connection can prevent confirmation of a stop, so supervised trials require an accessible physical power cutoff. [Execution harness](hardware/execute.py)

| Check | Current bound |
| --- | --- |
| Settled start and end joint error | 0.035 rad, approximately 2 degrees |
| Joint-path deviation | 0.06 rad, approximately 3.4 degrees |
| Tool-path deviation | 12 mm |
| Jaw-opening deviation | 0.035 of normalized travel |
| Episode age | 15 minutes |
| Fixed-camera local tile mean change | 0.10 on a 0–1 intensity scale |
| Wrist-camera landmark residual | 6 pixels |
| Wrist-camera frame and pose skew | 120 ms |

These are locally defined engineering defaults saved with the submission. They need validation on the physical arm. Physical execution requires a workspace survey in the robot base frame. The reconstructed table and obstacle measurements must agree with the survey within 5 mm and have no unresolved uncertainty. Moving wrist-camera monitoring also needs measured intrinsics, distortion, a camera-to-tool transform, and visible surveyed markers on the table and each obstacle. Coverage, occlusions and unmarked objects limit visual drift detection. Optical and workspace measurements are separate from servo calibration. [Contracts and bounds](application/contracts.py) · [Survey and camera conventions](application/README.md)

## Setup

Use Git, Make, uv and Python 3.13. The pinned RUA wheel supports Apple Silicon macOS 14+ and Linux x86-64 with glibc 2.39+. Linux offscreen rendering needs OSMesa or a supported `MUJOCO_GL` backend. [Upstream simulation guide](https://github.com/Hebbian-Robotics/rua/blob/84f219aa6cd8033a4a15bf177cb12044171fc0b6/docs/simulation.md)

```sh
git clone --recurse-submodules git@github.com:devYaoYH/rua_agent.git
cd rua_agent
make agent-setup
make agent-smoke
```

Setup installs the locked application environment and pinned dependencies, exposes the robotics plugin and seven canonical MuJoCo skills under `.agents/`, and prepares the simulator configuration. The smoke command runs a box-on-plane rollout and render, then a synthetic SO-101 reach. It prints the episode directory.

For hosted agent calls, set `GEMINI_API_KEY` in the shell or the ignored project `.env`. A synthetic-photo request exercises the hosted planning path.

```sh
.venv/bin/python -m application.workflow --fixture \
  --goal "Move the tool 25 mm left at its current height and forward position"
```

For physical use, keep the native calibration pair at `arms/<USB-serial>/setup.toml` and `calibration.json` under a private setup directory. Set `SO101_SETUP_DIRECTORY` to that directory and `SO101_SERIAL` to the adapter serial. The launcher also discovers a single project-local `so101-*-calibration-*` bundle. Simulation mirrors the five calibrated arm-joint stops and uses the soft-gripper and wrist-camera assembly. A checkout without calibration uses nominal limits.

Start the calibrated physical RUA station on loopback port 8792 using the hardware guide, then start the listener with the appropriate camera and measured survey.

```sh
make agent-listen CAMERA=usb:0 OVERVIEW_CAMERA=usb:1 SURVEY=hardware/local/workspace.json
```

Direct USB capture uses the video device index. A RUA camera name such as `wrist` selects a camera published by the station. The listener reconstructs the captured setup and prompts for a goal. After reviewing the episode, invoke the local harness.

```sh
EPISODE="/absolute/path/to/runs/agent-episode"
.venv/bin/python -m hardware.execute inspect "$EPISODE"
.venv/bin/python -m hardware.execute preflight "$EPISODE"
.venv/bin/python -m hardware.execute execute "$EPISODE"
```

Preflight expects an enabled, stationary arm holding the rehearsed start pose. Verify physical clearance and support before enabling. The planning listener handles scene reconstruction and simulation. Hardware execution uses the separate local harness. [Hardware station setup](hardware/README.md) · [Detailed application guide](application/README.md)

## Browser control panel and waypoint pad

Run `uv run --locked python -m web_controls --wrist-control hardware` and open
[the local panel](http://127.0.0.1:8788/). It keeps the wrist camera visible beside
an X/Y/Z draft pad, measured waypoint capture, top/side route views and JSON
import/export. RUA checks endpoint IK and compiles a continuous route without
executing it. Separate manual joint/gripper controls require explicit enabling.
See [web-controls setup and another-laptop handoff](web_controls/README.md).

The panel also has an iPad 3D Cartesian joystick and reviewed voice/typed commands.
Opt in to an open Wi-Fi endpoint with `--host 0.0.0.0 --public-url
http://LAPTOP_IP:8788`. Use the iPad keyboard's dictation on plain HTTP; direct
browser audio recording is available on localhost. See the same guide for
held-input X/Y/Z streaming, draft modes, Gemini transcription and voice-step confirmation.

## Episode outputs

| File | Content |
| --- | --- |
| `photo.jpg`, `capture.json` | Input image, measured state and calibration/configuration identities |
| `survey.json` | Workspace measurements when supplied |
| `scene.json`, `scene.mjb` | Reconstructed scene and compiled MuJoCo model |
| `request.txt`, `proposal-*.json`, `route.json` | User goal, route candidates and accepted route |
| `scene.jpg`, `review.html`, `trajectory.mp4` | Two scene views and a synchronized overview/wrist film with expected landmark positions |
| `waypoints.json` | Per-frame projections, visibility, settled checkpoints and execution tolerances |
| `reconstruction.json`, `overview.jpg`, `stereo.json` | Reusable scene manifest, second camera image and triangulated survey corners when available |
| `trace.json` | Simulated joint and tool positions over time |
| `sequence.json` | Native RUA action sequence with timed joint goals |
| `submission.json` | File hashes, scene-match result and drift bounds, written after simulation passes |
| `hardware-step-*.json` | Native records for completed physical steps |
| `hardware-interruption.json`, `replan-request.json` | Interrupted step, completed moves, cause and replanning eligibility |
| `hardware-frames.jsonl`, `hardware-frames/`, `drift-report.json` | Timestamped camera and pose recordings, plus the offline audit result |

Coordinates use the robot base frame with +X forward, +Y left and +Z up. Station JSON uses metres and radians. Quaternion fields use x/y/z/w order. Jaw opening runs from 0 closed to 1 open. Load native station JSON with `--input-station` in the RUA CLI. [RUA control model](https://github.com/Hebbian-Robotics/rua/blob/84f219aa6cd8033a4a15bf177cb12044171fc0b6/docs/control-model.md)

## Verification and performance

The initial calibrated RUA rehearsal completed two free-space reaches with simulated endpoint errors of 2.68 mm and 2.70 mm. The camera-guided application has also produced synthetic episode bundles with traces and rendered trajectories. Physical execution and drift thresholds still need validation on the bench.

An informal local benchmark measured 677–684 simulated seconds per wall-clock second across three 60-second trials. It used the calibrated arm with six joints, 22 geoms, a 5 ms timestep and moving actuator targets. This measures physics stepping and excludes initialization, agent calls, RUA transport and rendering. Scene complexity and contacts change throughput. The separate RUA station demo runs at approximately real time. The agent application runs local offline rollouts and also renders frames.

Physical jaw endpoints can extend beyond nominal MJCF travel. The agent rollout converts the measured opening using the saved physical endpoints and rejects a start outside the model's jaw range. Grasp experiments need reconciled jaw geometry and travel, plus measured contact and payload behavior.

## Repository layout

| Directory | Responsibility |
| --- | --- |
| `application/` | Capture, hosted agent calls, contracts and interactive workflow |
| `planning/` | Direct SDK reach-planning example |
| `control/` | RUA sequence compilation |
| `simulation/` | Calibrated model preparation, station launcher, dynamics and renders |
| `hardware/` | Physical station instructions, monitored execution and visual drift checks |
| `web_controls/` | Local browser controls, wrist feed and read-only waypoint planning |
| `tests/` | Regression checks for submission and drift guards |
| `vendor/rua/` | Pinned RUA SDK, station profiles and reference MuJoCo fixture |
| `vendor/robotics-antigravity-plugin/` | Pinned Google DeepMind robotics skills |
| `runs/` | Ignored local episode artifacts and simulator working files |

Credentials, local calibration bundles, generated skills and `hardware/local/` measurements are ignored by Git.

The original station demo remains available through `make setup`, followed by `make station`, `make plant` and `make demo` in separate terminals. `make snapshot` captures its overview and wrist views. The simulator station binds to loopback port 8892. Stop its station terminal after use and let the plant exit.

## Central agent harnesses and tracing

Use the shared MCP or JSON tools with Codex, Claude Code, Antigravity or Pi. The package includes launch instructions, a Pi extension, a hosted function-call adapter and timestamped local trace reviews. [Harness integration guide](integrations/README.md)

## Chat demonstration

The operator console on port 8788 is the single web application. Its thin frontend proxies to an independent control service that owns robot connections, leases and the hosted Antigravity session. `make agent-demo` starts the same console against simulation. See [the console guide](web_controls/README.md).
