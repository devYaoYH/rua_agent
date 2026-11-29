# Browser arm controls and waypoint pad

The operator console is the single web app on **8788**. Its frontend only serves
assets and proxies authenticated requests. A separate persistent control service
on loopback **8793** owns the RUA client, robot lease, shared camera, joystick/voice
controllers and Antigravity session. Multiple laptops/tablets can connect to the
same frontend; motion still has one active operator and serialized commands.
Restarting the frontend does not terminate the backend or its conversation.

```sh
# Starts/reuses the independent backend, then serves the thin LAN frontend:
.venv/bin/python -m web_controls --wrist-control hardware --host 0.0.0.0 --port 8788

# Or run the two processes explicitly:
.venv/bin/python -m web_controls.service --target hardware --port 8793
.venv/bin/python -m web_controls --host 0.0.0.0 --port 8788
```

The standalone workspace servers on 8787/8790/8791 are retired. Simulation uses
the same console with `--wrist-control simulation` and an independent service on
8794. Service credentials live under ignored `runs/` with owner-only permissions;
the frontend never sends the backend token to browsers.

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
uv run --locked python -m web_controls --wrist-control hardware
```

Open **http://127.0.0.1:8788/** on the laptop connected to the arm. The web server
binds to loopback by default. Start that laptop's calibrated physical RUA station using
the [hardware guide](../hardware/README.md). Publish the USB wrist camera through
RUA under the name `wrist`; check the actual feed after reconnecting. Options for
a different station, named camera or separate media companion are:

```sh
uv run --locked python -m web_controls --wrist-control hardware \
  --station http://127.0.0.1:8792 --camera wrist \
  --media-server http://127.0.0.1:8781 --port 8788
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

## iPad and open Wi-Fi access

On the laptop connected to the arm, use its Wi-Fi IPv4 address in `--public-url`.
Both devices should be on the same network. For example:

```sh
uv run --locked python -m web_controls --wrist-control hardware --host 0.0.0.0 \
  --public-url http://192.168.1.20:8788
```

Open that exact URL in Safari on the iPad. Allow the laptop's incoming connection
when its OS firewall asks. This opt-in mode is plain HTTP with no login or device
pairing: devices on the network can access the wrist feed and controls. The panel
retains exact Host/Origin checks, its request token, manual leases and native arm
guards. A different port needs both `--port` and the same port in `--public-url`.

The touch layout keeps the wrist feed visible. In **Live 3D · X/Y + Z**, choose
**Enable & hold for 3D control**, then hold the circular X/Y joystick and/or the
vertical Z control to steer the tool in the robot's base frame. The X/Y stick
maps up to +X (forward), left to +Y (left); the Z stick maps up to +Z. Two fingers
can combine all three axes. Total requested Cartesian speed is capped at the
selected 1, 3 or 5 mm/s; the native joint stream is capped at 3°/s.

Releasing either control, pointer cancellation, losing focus or hiding the page
ends the gesture and requests Stop & Hold. Release all fingers before restarting.
A local 350 ms missing-input watchdog stops even if the browser never sends its
release packet. This is an input deadline, not a measured physical stopping-time
guarantee. Native lease expiry and stream timeouts remain additional guards.

One native RUA stream receives locally previewed joint goals.
The backend schedules updates at a 40 ms cadence (including local work), ramps
Cartesian velocity at 20 mm/s², and progressively reduces target advancement as
tracking lag approaches 3 mm. It preserves the 6 mm hard tracking corridor and
stops if measured motion stalls. A blocked held stick stays visibly blocked
until release; it never automatically starts a new gesture. Stop diagnostics
distinguish operator release from actual RUA lease loss.

Each update needs
exact IK with the starting wrist orientation locked; approximate/refused targets
stop the stream. No cloud calls occur in the motion loop. Feedback, camera source
timestamps, lease, revision and command identity are monitored. A target leading
feedback by over 6 mm, ineffective measured motion, an IK branch change, or a
gesture exceeding 15 seconds / 50 mm ends control. The five-axis arm may refuse
directions with the chosen locked orientation; adjust its posture using the
manual controls instead of forcing a projection. Native limits and force guards
are unchanged. This is supervised teleoperation, not collision-free path planning
or object-contact detection; inspect the workspace and measured feedback.

In **Draft X/Y** or **Draft X/Z**,
the joystick continuously edits the draft target at the selected rate. Release,
pointer cancellation, losing focus or hiding the page centers the stick and ends
input. Select **Add draft waypoint** to store that target. The step pad remains
available. A keyboard user can focus the joystick and use the arrow keys.

Voice-requested joint/gripper steps still use their separate one-time confirmation.
Live spatial joystick input uses the held controls as its movement authorization.

## Voice and typed commands

On the laptop's localhost page, **Record command** requests microphone access for
one clip of at most 15 seconds. **Finish recording** stops the microphone and sends
the clip to Gemini for transcription; cancellation or hiding the page discards it.
The server accepts at most 2 MB and does not save raw audio. The default audio
model is `gemini-3.8-flash`; use `--voice-model` to select another Gemini audio model
available to your key. This is separate from Robotics ER scene assessment.

iPad Safari does not allow browser microphone capture on plain Wi-Fi HTTP.
Use the iPad keyboard's **dictation microphone** in **Transcript or typed command**,
or type the command there. Browser microphone capture needs a secure context;
HTTPS setup is deferred. The interface labels that limitation rather than
pretending the microphone is available. OS keyboard dictation uses the iPad's
own configured dictation service; this application receives only its text.

**Review command** uses a fixed English command grammar. Examples:

| Command | Result |
| --- | --- |
| `Draft up five millimeters` | Edits the planned target by +5 mm world Z |
| `Add waypoint` | Stores the current draft target |
| `Capture live pose` | Reads a stationary measured pose |
| `Preview path` | Checks and compiles the draft without execution |
| `Rotate base plus one degree` | Prepares one reviewed live joint step |
| `Close gripper five percent` | Prepares one reviewed live gripper increment |
| `Ask Gemini inspect the scoop and its support` | Requests scene assessment only |
| `Stop` | Requests Stop & Hold |

Read-only commands need **Apply to panel**. A live step needs **Confirm live step**
within 15 seconds and remains tied to its operator session, measured start, command
generation and camera freshness. Confirmations are single-use. Stop, intervening
motion, expiry, stale feedback or lease loss blocks the step. New voice input and
manual actions cancel the prior review. Speech cannot enable torque, disable it,
home, confirm another command or execute a waypoint trajectory. The STOP button
and Esc remain available while recording or transcribing; transcription latency
is not an emergency-stop mechanism.

Audio transcription uses Gemini's [audio understanding API](https://aistudio.google.com/docs/audio).
Recording uses the browser [MediaStream Recording API](https://www.w3.org/TR/mediastream-recording/).

## Manual controls and Gemini

The separate **Live joint jog** controls actuate only after the operator chooses
**Enable & hold current pose**. Drag a joint slider to choose an angle within
the arm's calibrated limits, then release to move at the selected speed. Each
gripper click changes the opening by 5%; native limits and guards remain active. **STOP & HOLD** / **Esc**
keeps torque on. **Release control** stops and returns the lease. Hiding the tab
or losing its heartbeat stops and releases the manual session. **Power off servos…** needs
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
node --check web_controls/arm_panel/voice.js
node --check web_controls/arm_panel/touch.js
node --test web_controls/tests/test_client.cjs
```

The guards, stream lifecycle and planning paths are covered with synthetic telemetry. Physical
trajectory accuracy, camera geometry and grasping still require bench validation.
