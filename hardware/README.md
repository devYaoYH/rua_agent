# Use the saved SO-101 setup

The project accepts the native RUA setup bundle. Its root contains `arms/<USB-serial>/setup.toml` and `calibration.json`. Keep the pair together. The TOML identifies the assembly, motor mapping, joint alignment and jaw endpoints. The JSON stores the servo homing offsets and encoder travel. RUA auto-selection loads both when it finds the matching USB adapter. [RUA setup guide](https://github.com/Hebbian-Robotics/rua/blob/84f219aa6cd8033a4a15bf177cb12044171fc0b6/docs/so101-calibration.md)

## Bring up the physical station

From the project root, substitute the bundle path and serial printed by `make station`. With the arm supported, connect its controller and start a separate local station. The command below uses the physical API port 8792.

```sh
export SO101_SETUP_DIRECTORY="/absolute/path/to/the/calibration-bundle"
export SO101_SERIAL="the USB serial under arms/"
BIN="$PWD/vendor/rua/examples/mujoco_sim/.venv/bin"
"$BIN/rua" serve --local-only-no-remote-cameras --profile auto \
  --so101-config-directory "$SO101_SETUP_DIRECTORY" --so101-serial "$SO101_SERIAL"
```

RUA resolves the connected adapter by serial and may install the saved calibration in its local LeRobot cache. Before enabling torque, confirm the assembly, joint directions, jaw travel and tool pose against the real arm. Measure the mounting height and table frame and compare the physical start pose with the rehearsal's `start.json`. Keep clearance through both reaches and a physical power cutoff within reach. [Hardware operating guide](https://github.com/Hebbian-Robotics/rua/blob/84f219aa6cd8033a4a15bf177cb12044171fc0b6/docs/hardware.md)

## Transfer the sequence

In a second terminal, set `SEQUENCE` to the accepted rehearsal's `sequence.json`. Inspect state and compile the exact file against hardware. These two commands require no motion lease.

```sh
BIN="$PWD/vendor/rua/examples/mujoco_sim/.venv/bin"
HW="http://127.0.0.1:8792"
"$BIN/hebbian-rua" --server "$HW" --raw state
"$BIN/hebbian-rua" --server "$HW" compilation compile --input-station "$SEQUENCE"
```

For a supervised first trial, preview the poses on the physical station from its actual start state. Once the arm is ready, enable it with `hebbian-rua --server "$HW" enable` and use `hebbian-rua --server "$HW" compilation run <hardware-compilation-id>` from the same bin directory. This acquires a lease and waits for the result. The hardware station generates its own timing and can refuse a step or stop early. Compare the achieved positions, loads and tracking with the simulated record.

## Scope of the match

The simulator mirrors five calibrated revolute joints. RUA's fixture models the soft gripper and wrist-camera mount and uses nominal jaw endpoints of 0 and 1.5 rad. Compare both measured jaw endpoints with the MJCF joint and actuator travel before using opening fractions in a grasp experiment. TPU deformation, object friction, payload and servo lag need physical measurements. The fixture caps reported effort below the station trip limit. A camera-guided metric task also needs measured intrinsics and a camera-to-tool transform. [MuJoCo fixture](https://github.com/Hebbian-Robotics/rua/tree/84f219aa6cd8033a4a15bf177cb12044171fc0b6/examples/mujoco_sim)

## Calibrate the wrist camera

Use the [ChArUco wrist-camera guide](wrist-calibration.md) for the photographed
7×5 / 6×6-code board (confirmed 20 mm squares / estimated 16 mm markers)
or the original 5×7 / 4×4-code, 30/22 mm board selected explicitly by JSON.
`python -m hardware.calibrate_wrist` captures
camera-only intrinsic views and paired RUA tool poses, fits the camera-to-tool
transform, and exports calibration after independent validation. Capture reads
feedback without enabling torque or commanding motion; position the arm using
your existing controller.
