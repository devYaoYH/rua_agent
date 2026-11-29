# Browser arm controls and waypoint pad

This local web panel adds a wrist-camera feed, measured joint feedback, manual
joint/gripper controls, and a separate waypoint editor to the existing RUA
station. The waypoint pad edits a draft; it never executes a trajectory or
acquires a lease. The existing agent workflow and hardware execution harness
are unchanged.

## Run on another laptop

Use the repository's Python 3.13 environment and locked dependencies. The panel
does not require the simulator, submodules or a Gemini key to start:

```sh
uv sync --locked --python 3.13
uv run --locked python -m web_controls
```

Open **http://127.0.0.1:8796/** on the laptop connected to the arm. The web server
binds only to loopback. Start that laptop's calibrated physical RUA station using
the [hardware guide](../hardware/README.md). Publish the USB wrist camera through
RUA under the name `wrist`; check the actual feed after reconnecting. Options for
a different station, named camera or separate media companion are:

```sh
uv run --locked python -m web_controls \
  --station http://127.0.0.1:8792 --camera wrist \
  --media-server http://127.0.0.1:8781 --port 8796
```

Omit `--media-server` to use the SDK's normal station/media discovery. The pad
stays usable for offline drafts when the arm or camera is disconnected. Live
capture and RUA checking require fresh, healthy stationary arm feedback. An
unavailable camera is labelled offline rather than represented as live.

The source machine's calibration, credentials, recordings and learning database
are not included. For the **same physical arm**, privately transfer its matching
native setup bundle, set `SO101_SETUP_DIRECTORY` and `SO101_SERIAL` as described
in the hardware guide, and verify the assembly, limits and model alignment on
the new station. A different arm needs its own calibration. Saved browser drafts
do not transfer with Git: use **Export JSON** / **Import JSON** to move them.

## Capture and preview waypoints

1. Choose **Capture live pose** to save the stationary measured tool pose, joint
   angles, gripper context, source timestamp and robot identity. This does not
   enable motors. When offline, **Use last-known pose** explicitly creates an
   unverified reference from cached telemetry instead.
2. Select a waypoint and use the **X/Y/Z** pad at 1, 5 or 10 mm per click. Choose
   **Add draft waypoint** or **Update selected**. Coordinates follow the robot
   base: +X forward, +Y left, +Z up. Orientation stays at the selected pose;
   gripper opening is context only.
3. Reorder or remove points, up to 24 total. Inspect the top/side views and scrub
   along the waypoint polyline. Drafts persist in this browser and export as JSON.
4. Choose **Check with RUA** while the connected arm is stationary. Every target
   needs an exact native IK preview. The server rejects approximate/refused poses
   and compiles one move with moving waypoints **without starting it**. Robot
   changes invalidate the check; imports always need checking again.

The plots are geometric waypoint guides, not the controller's timed joint
interpolation. Structural compilation and endpoint IK do not verify swept
clearance, contact, dynamics or grasp success. Drafts are not accepted physical
execution episodes for `hardware.execute`; they lack its rehearsal and preflight
evidence. There is no waypoint execution button in this version.

## Manual controls and Gemini

The separate **Live joint jog** controls actuate only after the operator chooses
**Enable & hold current pose**. Each click moves one joint by 1–5 degrees or the
gripper by 5%; native limits and guards remain active. **STOP & HOLD** / **Esc**
keeps torque on. **Release control** stops and returns the lease. Hiding the tab
or losing its heartbeat stops and releases the manual session. Torque off needs
explicit physical-support confirmation. Do not run competing control sessions.

The optional Gemini section sends selected camera views and measured feedback to
Google for one bounded proposal and a separate experience review. To use it,
copy [`.env.example`](.env.example) to the repository-root `.env` and set this
laptop's own `GEMINI_API_KEY`, or set it in the environment. The key remains
server-side. The UI defaults to Robotics ER 2; it does not require an AI Studio
login. Gemini never enables motors automatically. Its existing scene, freshness,
depth, preview, lease and calibrated-limit checks still apply.

Local experience and traces go under the ignored repository-root `.local/`.
Manual waypoint capture/preview makes no cloud calls. Neither a completed motor
command nor a model review proves a successful grip.

## Tests

Run the panel's tests without a robot or Google API call:

```sh
uv run --locked python -m unittest discover -s web_controls/tests -t .
node --check web_controls/arm_panel/panel.js
node --check web_controls/arm_panel/waypoints.js
```

The guards and planning paths are covered with synthetic telemetry. Physical
trajectory accuracy, camera geometry and grasping still require bench validation.
