# RUA Lab

A local chat interface driven by hosted Antigravity, connected to the shared robotics tool catalog. The workspace shows an exocentric scene and an egocentric wrist camera side by side. Both follow the accepted MuJoCo rollout during playback.

The server opens a persistent `bin/rua-tools mcp` stdio connection. Hosted function calls and manual controls use this connection and its discovered schemas. Changes to the tool catalog start a fresh hosted interaction while retaining local transcript and submission history.

## Manual joint control

Start the local RUA simulation station, mesh-based plant and interface in separate terminals:

```sh
.venv/bin/python -m simulation.launch station
.venv/bin/python -m demo.plant
.venv/bin/python -m demo.server --port 8787 --session demo-scoop-lab
```

Open http://127.0.0.1:8787 and choose **Live controls**, then **Enable arm** if disabled. Both cameras now come from the actual RUA MuJoCo plant. Select Base, Shoulder, Elbow, Wrist tilt, Wrist roll or Gripper. Use the rotation/open-close arrows, or focus the manual panel and press Left/Right. Up/Down selects the next joint; Escape and Stop interrupt an active command. Typing in chat and form fields does not command the arm. Key autorepeat is ignored and movement commands cannot overlap.

Fine, Normal and Large request 1°, 3° and 6° joint rotations; gripper steps are 4%, 10% and 20% of travel. Directions refer to local joint axes. Measured values appear beside the arrows. SDK completion tolerances mean measured travel can differ slightly from the request. The station enforces calibration limits, leases, revisions and configured guards. Direct jogs do not run the reviewed-trajectory visual drift monitor.

**Review trajectory** returns to saved rehearsal playback. The live station and saved planning captures are separate scene states. This interface rejects hardware targets. The SO-101 has five arm joints and one gripper channel.

```sh
.venv/bin/python -m robotics_tools.verify_joints
.venv/bin/python -m demo.verify_controls --hosted
node --test tests/manual_controls.test.cjs
```

Reports: `runs/mcp-joint-verification.json` and `runs/manual-control-verification.json`.

## Run

From the project root, with the existing project environment and GEMINI_API_KEY available in the shell or private .env file:

    .venv/bin/python -m demo.server --port 8787 --session demo-scoop-lab

Open http://127.0.0.1:8787. Reusing the session name restores its transcript, artifact history and hosted conversation. A different demo-prefixed name creates a fresh workspace.

The demonstration loads the scoop and tray from experiments/scene-modeling-pilot, the existing calibrated SO-101 joint limits and the RUA soft-gripper/wrist-camera assembly. Asset positions are configured for this mock workspace. The application's callable function catalog is restricted to simulation operations.

## Demonstration

1. Ask “Pick up the scoop and hold it 80 mm above the table. Show me the full rehearsal.”
2. Review the scene and wrist playback, stage checkpoints, measured endpoints and RUA-style JSON.
3. Ask “Run the latest inspected trajectory in simulation.”
4. Use the drift recovery suggestion to inject a 30 mm tool offset. The local path monitor stops the replay against its 12 mm bound. The agent receives a fresh capture at the last valid simulated state and plans the remaining absolute destination.
5. Review the replacement and ask the agent to resume the mock run. The completed example session includes this recovery execution.

The pickup has eight named stages across thirteen native joint/gripper actions: clear workspace, open gripper, approach handle, descend, close, verify the mock grasp, lift and hold. Cartesian descent and lift use intermediate targets. The controller uses an angled approach that fits the calibrated wrist limits.

The scoop has a free joint and participates in MuJoCo dynamics. A proximity- and closure-gated weld models the mock grasp. Pickup completion requires measured object lift and floor clearance within the rollout's 12 mm tool tolerance, followed by a two-second hold. Frictional grasp robustness and TPU deformation require additional physical validation.

Mock execution replays the accepted physics observations through the same joint/tool path guard used by the local harness. Drift injection, stop and recovery are deterministic local operations. Hosted Antigravity handles instructions, tool selection, planning requests and replanning.

## Review and records

The application provides timeline scrubbing, playback speed, stage selection, plan history, tool activity, sequence download and per-trajectory review links. The session review saves the transcript and all planned videos.

Each session is stored under runs/<session>/:

- session.json stores UI state and hosted interaction/environment IDs.
- review.html provides a recorded review of the demonstration.
- Tool episodes contain scene.mjb, camera images, trajectory.mp4, trace.json, waypoints.json and sequence.json.
- Pickup episodes include pickup-result.json and a hashed mock-submission.json.
- Replay episodes include mock-feedback.json and a single-use execution marker.
- runs/traces/<session>/ contains the tool timing trace.

Camera optics are nominal. Workspace placement, object physics and the grasp attachment are simulation assumptions. The application uses mock inputs and an explicitly simulated execution boundary.

## Verification

The local tool flow exercises pickup, execution, injected drift and recovery:

    .venv/bin/python -m demo.verify_tools

The browser verification uses an isolated Playwright installation and a cached Chromium executable. It submits real chat requests to the running hosted application, reviews the pickup, executes the simulation and checks drift-triggered replanning:

    /tmp/rua-demo-browser/bin/python -m demo.verify_browser

Browser screenshots and the verification report are saved in runs/demo-scoop-lab/. The tool-flow report is runs/demo-tool-verification.json.

The hosted adapter expands JSON schema references and tuple arrays into the function parameter form accepted by the managed agent. Full Pydantic input validation remains at the local tool boundary.
