# RUA-controlled SO-101 in MuJoCo

The Python planner sends structured actions to a RUA station. The station solves the arm motion, applies the profile limits, and closes the control loop against a MuJoCo SO-101. For physical trials, a second station uses the same SDK contract with RUA's Feetech driver and the arm's saved setup.

| Directory | Responsibility |
| --- | --- |
| `planning/` | Select world-frame targets, preview reachability and produce a native RUA action sequence. |
| `control/` | Compile the generated source against the target station through the Python SDK. |
| `simulation/` | Prepare pinned geometry, launch the station and physics plant, and run the rehearsal. |
| `hardware/` | Connect the matching physical station using its saved calibration and transfer a rehearsed sequence. |
| `vendor/rua/` | Pinned upstream Git submodule. Supplies the SDK dependency lock, profiles, arm geometry manifest and MuJoCo fixture. |
| `runs/` | Local start states, sequence JSON, measured execution records, images and station working files. Git ignores these and the private calibration bundles. |

## Run the virtual arm

Use Git, Make and uv on Apple Silicon macOS 14+ or Linux x86-64 with glibc 2.39+. The setup uses Python 3.13 and the fixture's locked environment. Linux camera rendering also needs OSMesa or a supported `MUJOCO_GL` backend. [Upstream simulation guide](https://github.com/Hebbian-Robotics/rua/blob/84f219aa6cd8033a4a15bf177cb12044171fc0b6/docs/simulation.md)

From the project root, run `make setup` once. It initializes the submodule, installs the wheel and fetches the pinned MuJoCo model. Then use three terminals in this directory.

1. Run `make station`. It binds the simulator API to loopback port 8892 and prints the calibration selection.
2. Once the station has created its plant socket under `runs/`, run `make plant`. This starts the headless physics scene and its overview and wrist cameras.
3. Run `make demo`. After it completes, `make snapshot` saves the two camera views. To end the session, press Ctrl-C in the station terminal and let the plant exit.

The launcher discovers a single `so101-*-calibration-*/arms/<serial>/` bundle in this repository. To select another, set `SO101_SETUP_DIRECTORY` (the parent of `arms/`) and `SO101_SERIAL` in both launch terminals. A fresh checkout without a bundle uses nominal joint limits. With a bundle, RUA validates the assembly, resolves the five arm joints' calibrated travel, and applies the stops to the controller, MuJoCo joints and actuators. The simulator keeps its own calibration cache. The jaw still uses the fixture's endpoints. [Upstream selection code](https://github.com/Hebbian-Robotics/rua/blob/84f219aa6cd8033a4a15bf177cb12044171fc0b6/station/src/so101.rs)

## What the rehearsal measures

The demo previews two points 220 mm forward and 160 mm above the table, with a 25 mm sideways move between them. Each preview must return a solution within tolerance. The planner keeps the chosen orientation, sets a 0.25 rad/s joint speed cap and emits one settled pose goal per step. The station compiles the sequence, prepares each step from measured state, and drives the plant under a control lease.

The demo prints its unique output directory. `start.json` records the initial state, `sequence.json` is the portable RUA source, and `execution.json` contains the actual command results. The printed endpoint error compares the requested tool position with the tool position reconstructed from the simulated joint feedback at completion. Cycle traces are under the station work directory. The targets are hand-specified; the simulation supplies evidence about reachability and tracking. This starter exercises free-space motion. For manipulation, add the object and fixtures to the scene and measure contact and grasp outcomes.

Sequence JSON uses the native station schema, with positions in metres, quaternions in x/y/z/w order and joint rates in radians per second. A gripper action uses a separate opening fraction, 0 closed to 1 open. Use `--input-station` with the RUA CLI to load this file. Upstream model tools also offer a millimetre/degree schema. [RUA control model](https://github.com/Hebbian-Robotics/rua/blob/84f219aa6cd8033a4a15bf177cb12044171fc0b6/docs/control-model.md)

For a physical trial, follow the [hardware guide](hardware/README.md).

## Camera-driven Antigravity application

Run `make agent-setup` for the locked application environment, the DeepMind robotics plugin, the seven canonical MuJoCo skills, and the calibrated simulation configuration. Run `make agent-smoke` for the offline rollout, render and SO-101 rehearsal. The application reads `GEMINI_API_KEY` from the shell or the ignored project `.env`.

To run the complete hosted workflow with a synthetic photo, use:

```sh
.venv/bin/python -m application.workflow --fixture --goal "Move the tool 25 mm left at its current height and forward position"
```

For the physical setup, start the calibrated physical RUA station, then use the [application guide](application/README.md). It covers camera selection, the interactive listener, scene measurements, trajectory review, drift detection, and the local execution harness.
