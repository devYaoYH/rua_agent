# Interface checkpoint

The interface is frozen for incoming changes. Local app: http://127.0.0.1:8787.

## Integration boundaries

- `web/index.html`, `web/style.css`, `web/app.js`: presentation, playback, chat and manual controls.
- `server.py`: session persistence and loopback HTTP. `/api/chat` submits agent requests; `/api/control` accepts `{tool, arguments}`. `/api/control/state` returns measured state; `/api/control/camera/{overview,wrist}` returns JPEGs.
- `transport.py`: persistent MCP subprocess and discovery. Both chat function calls and manual commands use this connection.
- `agent.py`: hosted Antigravity continuation, simulation tool allowlist and tool-catalog hash. A changed tool list starts a fresh remote interaction while local history remains available.
- `../robotics_tools/joints.py`: named joint movement through RUA leases, calibrated limits, speed bounds, revision checks and confirmed stop handling.
- `plant.py`: actual RUA MuJoCo plant using the mock scoop/tray meshes. Station port 8892; web port 8787.

Preserve simulation target enforcement, rejection of overlapping movements, stop preemption, ignored key autorepeat and keyboard isolation from form inputs. Five joints plus the gripper are six control channels. Direct control uses station guards; reviewed trajectory drift monitoring is a separate path. Live station state and saved planning captures are separate, explicitly labelled views.

## Verification and remaining checks

- 18 Python tool/agent/boundary tests and 4 keyboard-routing tests passed.
- 17 real MCP simulation checks passed, including all joint directions, gripper, both cameras, bounds, stale revision and stop.
- Web checks confirmed live camera endpoints, hardware-target rejection, overlapping-command rejection and stop during a movement.
- The live hosted smoke test exposed tool-list continuation and multimodal result formatting issues. Both have fixes and regression coverage. The latest multimodal fix still needs a fresh hosted end-to-end run: `.venv/bin/python -m demo.verify_controls --hosted`.
- Browser automation was unavailable in this session; the panel-open request was queued. Visual review remains outstanding.
- Restart the web server after incoming changes to reload Python and its MCP subprocess.

The shared worktree also contains ongoing calibration/workflow edits outside this checkpoint. Keep those edits and local calibration/input assets in place. Do not reset or clean the shared worktree when changing the interface. Codex's `rua_robotics` MCP registration is local user configuration, outside Git.
