# Swappable central agent harnesses

The local `robotics_tools` package exposes one validated tool catalog through MCP stdio, a JSON CLI, a Pi extension and a hosted Antigravity function-calling adapter. Choose the central agent independently of the simulator and RUA hardware execution harness. Scene and route proposals are explicit tool inputs. The existing `application.workflow` command remains available as the original Antigravity-driven workflow.

```mermaid
flowchart TD
    C["Codex or Claude Code"] --> M["MCP stdio"]
    G["Antigravity IDE or CLI"] --> M
    P["Pi extension"] --> J["JSON CLI"]
    H["Hosted Antigravity agent"] --> F["Function-call adapter"]
    M --> T["Shared robotics tool catalog<br/>Validation and timestamped tracing"]
    J --> T
    F --> T
    T --> S["Capture, environment construction<br/>MuJoCo simulation and review"]
    T --> R["RUA hardware harness<br/>Preflight, execution and drift checks"]
```

## Install and inspect

From the repository root, run the existing setup and the new transport smoke test.

```sh
make agent-setup
bin/rua-tools list
bin/rua-tools smoke
```

The smoke test uses a synthetic camera capture, supplies its known scene and a 25 mm lateral route, builds the environment, simulates, exports the review, and inspects the submission. It also checks that the synthetic submission is rejected by physical preflight. macOS offscreen rendering needs access to the graphics context. Linux uses the configured `MUJOCO_GL` backend.

The launcher resolves its own checkout and virtual environment, so an absolute path works from another working directory. `make agent-setup` recreates the ignored project skills and dependencies after cloning. Standard MCP and Pi adapters use the current agent's provider authentication. Hosted Antigravity uses `GEMINI_API_KEY` from the shell or private `.env`.

## Codex and Claude Code

Use the traced one-shot runner to attach this checkout's MCP server and record native JSON events alongside tool timings. The runner retains each harness's existing permissions and authentication. Claude defaults to the required `claude-haiku-5-5`.

```sh
bin/rua-tools agent --harness codex \
  "Use a fixture capture, rehearse a 25 mm lateral reach and show me the review."

bin/rua-tools agent --harness claude \
  "Use a fixture capture, rehearse a 25 mm lateral reach and show me the review."
```

For interactive sessions, register the absolute launcher path with the harness's MCP manager. These commands show the CLI syntax. Run them with the desired harness installed.

```sh
codex mcp add rua_robotics -- "$PWD/bin/rua-tools" mcp
claude mcp add --transport stdio rua_robotics -- "$PWD/bin/rua-tools" mcp
```

`bin/rua-tools config codex` prints a TOML server entry for this checkout. `bin/rua-tools config claude` prints an `mcpServers` JSON object. Give the central agent the instructions in `integrations/AGENT.md`. Interactive MCP calls record tool events and agent-supplied progress notes. The traced runner additionally records native provider events. [Codex MCP documentation](https://developers.openai.com/codex/mcp) · [Claude Code MCP documentation](https://code.claude.com/docs/en/mcp) · [Claude streaming events](https://code.claude.com/docs/en/headless)

## Gemini Antigravity

### USB Android camera photos (Codex and Antigravity IDE/CLI)

The additional `adb_camera` MCP server exposes `adb_devices` and
`adb_camera_photo`. It opens the tethered phone's still-camera app, presses its
shutter once, waits for a new DCIM image, and returns an inline preview plus the
full-resolution original under `runs/adb-camera/`. It captures camera photos only.
The phone must be unlocked, authorized for USB debugging, and past its initial
camera permission/setup dialogs. Camera apps must handle `KEYCODE_CAMERA` and
save their photos under DCIM; unsupported apps return a timeout without an old image.

```sh
.venv/bin/python integrations/install_adb_camera.py
bin/adb-capture devices
bin/adb-capture photo --serial SERIAL
```

The installer preserves unrelated MCP entries and backs up changed configuration.
It registers the server and `adb-camera` skill in Codex and Antigravity's personal
configuration; it also updates the legacy Antigravity configuration when present.
Reload the harness's MCP servers or start a new chat after installation. The traced
Codex runner attaches this server explicitly. `make agent-setup` exposes the skill
in this workspace. The same `adb_devices` and `adb_camera_photo` functions are also
in the shared robotics catalog, so hosted Antigravity receives them through its
local function-calling bridge without reading IDE configuration.

Set `ADB_PATH` in the server environment to override the platform-tools executable;
set `ADB_CAPTURE_DIR` to change the host output folder. The saved JSON sidecar
records the device serial, source path, dimensions and capture/retrieval times.
The original photo remains on the phone and the camera remains open.
[Android ADB reference](https://developer.android.com/tools/adb) ·
[Android still-camera intent](https://developer.android.com/guide/components/intents-common#Camera) ·
[Antigravity discovery paths](https://antigravity.google/docs/customization-discovery/)

### Existing robotics integration

The orchestration catalog includes five connected stages:

| Stage | Callable tools |
| --- | --- |
| Calibrated RUA control | `robotics_calibration`, `robotics_joint_state`, `robotics_jog_joint`, `robotics_wrist_move` |
| Exocentric phone capture | `adb_devices`, `adb_camera_photo` |
| Hosted 3D scene modelling | `robotics_reconstruct` |
| SO-101 MuJoCo rehearsal | `robotics_build_environment`, `robotics_simulate`, `robotics_inspect` |
| Monitored physical execution | `robotics_preflight`, `robotics_execute`, `robotics_stop` |

`robotics_reconstruct` accepts a physical capture episode, optional ADB scene-photo
episode and measured survey. It calls the hosted Antigravity robotics runtime and
returns validated conservative boxes/open trays, uncertainty, provenance and a
derived capture ID for environment construction. The phone image is supplementary
context; it does not provide metric stereo or replace the calibrated wrist monitor.

Failed physical preflight/execution returns `ok=false` with structured `escalation`:
the cause, original goal, absolute targets, completed moves, whether replanning is
allowed, and the next action. The host also saves `orchestration-escalation.json`.
`replan_required` returns control to the agent for a new capture/rehearsal/review;
`operator_required` blocks further application motion pending operator recovery.
Used submissions are never automatically retried or resumed.

For the local IDE or CLI, merge the output of `bin/rua-tools config antigravity` into the selected MCP configuration. Antigravity supports workspace `.agents/mcp_config.json` and its global configuration. Set `RUA_TRACE_SESSION` in the server entry's `env` to group that session's tool events under a recognizable name. This package prints the configuration and leaves installation to the chosen harness. [Antigravity MCP configuration](https://antigravity.google/docs/mcp)

For the hosted agent, use the function-calling runner. It forwards the same schemas, executes requested tools on this machine, sends image results back as multimodal input, and continues the same remote interaction with the same tool definitions.

```sh
bin/rua-tools agent --harness antigravity \
  "Use a fixture capture, rehearse a 25 mm lateral reach and show me the review."
```

Hosted turn durations include remote agent work and network latency. Provider-reported steps and usage are saved when returned. The continuation adapter is covered by a mocked regression test. A live run requires an account with access to `antigravity-preview-09-2026`. [Hosted function-calling protocol](https://aistudio.google.com/docs/antigravity-agent#function-calling)

## Pi

Load the extension explicitly from the checkout.

```sh
pi -e "$PWD/integrations/pi-extension.ts"
```

The extension discovers schemas from `bin/rua-tools list` and registers them through `pi.registerTool`. It invokes the JSON CLI with argument arrays, forwards cancellation, and returns image blocks for photo tools. It also records turn durations, assistant response durations, provider-exposed message content and usage. Each loaded extension gets one trace session. Supply `integrations/AGENT.md` as the operational instructions for that session. The extension uses the current Pi package names, with type-only imports. [Pi extension API](https://github.com/earendil-works/pi/blob/main/packages/coding-agent/docs/extensions.md)

## Tool contract

The accepted physical wrist calibration defaults to `hardware/local/so101-wrist/.robot_calibration.json`; override its location with `RUA_WRIST_CALIBRATION`. `robotics_calibration` with `{"target":"hardware"}` returns measured intrinsics, distortion, camera-to-tool transform, camera source, resolution and held-out validation residuals. The loader checks the selected robot setup identity and acceptance. Hardware wrist camera calls use the saved USB source and reject resolution mismatches. Physical captures using the wrist alias save the calibration into their hashed episode; environment construction applies those optics automatically and rejects conflicting survey optics. Simulation never loads this physical profile. The calibration supplies optics, not surveyed workspace landmarks, so it does not replace the scene survey required for monitored physical execution.

| Tool | Purpose |
| --- | --- |
| `robotics_joint_state` | Read five named joint angles/limits, gripper, revision and measured pose |
| `robotics_arm_power` | Enable or disable the selected RUA arm |
| `robotics_jog_joint` | Jog one named joint in a positive/negative direction, default 6 degrees |
| `robotics_set_gripper` | Set gripper opening from 0 closed to 1 open |
| `robotics_control_stop` | Stop and hold the selected RUA arm, default simulation |
| `robotics_control_camera` | Capture the station's live wrist or overview camera |
| `robotics_capabilities` | Obtain supported scope, scene/route/survey schemas, units, bounds and available skills |
| `robotics_skill` | Read a local skill's instructions and locate its supporting scripts |
| `robotics_status` | Read the physical RUA station and camera list |
| `robotics_capture` | Save fresh physical telemetry/photos or a synthetic fixture |
| `robotics_build_environment` | Supply capture ID, scene JSON and optional survey to build a MuJoCo environment |
| `robotics_simulate` | Supply environment ID, goal and route JSON to produce a rehearsed submission |
| `robotics_artifact` | Read episode JSON/text or return JPEG/PNG content and local media paths |
| `robotics_inspect` | Verify a submission offline through the existing execution harness |
| `robotics_preflight` | Check live hardware and scene before execution |
| `robotics_execute` | Execute a reviewed, user-authorized submission with existing drift monitoring |
| `robotics_stop` | Request a physical stop and check confirmation |
| `robotics_trace_note` | Append a short progress or decision summary with a timestamp |
| `robotics_trace_report` | Generate the trace review and activity timing summary |

Every call returns an `ok` flag and either a `result` or typed `error`, plus the trace session ID. Captures, environments and submissions have separate immutable episode IDs. A failed simulation returns diagnostics and its failed episode ID in the error message. The central agent can revise the route against the same environment. Environment manifests check file hashes before simulation. Accepted submissions use the existing native RUA contract and physical preflight policy.

A custom harness can use the schemas directly and invoke the CLI without MCP. Supply JSON with `--json`, `--input path.json`, or stdin.

```sh
export RUA_TRACE_SESSION="my-robotics-session"
bin/rua-tools call robotics_capabilities --json '{}'
bin/rua-tools call robotics_capture --json '{"source":"fixture"}'
bin/rua-tools call robotics_build_environment --input environment-arguments.json
bin/rua-tools call robotics_simulate --input route-arguments.json
```

## Tracing and review

Each event has a UTC timestamp, Unix time, session ID and event type. Tool spans include call IDs, duration, outcome and episode ID. Agent notes record short decision/progress summaries. The central-agent runner also records the native Codex/Claude event stream or hosted Antigravity turn responses. Pi records turn and assistant-message events through its extension hooks. Available usage and cost fields come from the provider.

```sh
bin/rua-tools trace my-robotics-session
```

Open the returned `runs/traces/<session>/index.html` for a chronological, searchable timeline. It shows local-clock timestamps, elapsed time, activity durations, summaries and expandable event details. `events.jsonl` is the underlying record. Activity totals can overlap because an agent run contains model turns and tool spans. The report labels measured spans and preserves provider events for further analysis. Provider-visible reasoning summaries and explicit agent notes depend on what the chosen harness exposes. Tool-only MCP sessions provide tool durations and notes. Native runner sessions add the surrounding agent events.

Trace files are local and ignored by Git. Credential fields and image payloads are omitted from structured trace events. Prompts and provider responses can contain task context. Physical submissions still need bench validation of the current tolerances and camera coverage. [Application operating guide](../application/README.md)
