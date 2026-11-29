"""Hosted orchestration agent for the single operator-console application."""

import asyncio
import base64
import json
import hashlib
import time

from google import genai

from application.contracts import ROOT
from application.antigravity import AGENT, MODEL, agent_config
from robotics_tools.hosted import pending_calls, function_result

ALLOWED = {
    "adb_devices",
    "adb_camera_photo",
    "robotics_reconstruct",
    "robotics_joint_state",
    "robotics_arm_power",
    "robotics_jog_joint",
    "robotics_wrist_move",
    "robotics_set_gripper",
    "robotics_control_stop",
    "robotics_control_camera",
    "robotics_capabilities",
    "robotics_skill",
    "robotics_capture",
    "robotics_build_environment",
    "robotics_simulate",
    "robotics_artifact",
    "robotics_inspect",
    "robotics_mock_execute",
    "robotics_plan_pickup",
    "robotics_trace_note",
    "robotics_trace_report",
}

HARDWARE_ALLOWED = (ALLOWED - {"robotics_mock_execute", "robotics_plan_pickup"}) | {
    "robotics_calibration",
    "robotics_status",
    "robotics_preflight",
    "robotics_execute",
    "robotics_stop",
}
HARNESS_VERSION = "orchestration-v2"


def allowed_tools(target):
    return HARDWARE_ALLOWED if target == "hardware" else ALLOWED


HARDWARE_INSTRUCTIONS = """
You are the main orchestration agent for the physical RUA SO-101 application.
Use the attached tools to observe, delegate modelling, rehearse and execute the user's task.
Read robotics_capabilities, robotics_calibration(target=hardware), and robotics_joint_state
before planning physical motion. Physical motion requires the user's explicit instruction;
do not enable or move the arm just to test the system. All direct controls use target=hardware.

For a real scene, use adb_devices and adb_camera_photo for a fresh exocentric phone photo,
and robotics_capture(source=physical,camera=wrist) for calibrated arm telemetry and wrist
imagery. The ADB image is unsynchronized scene context, not an execution-monitor camera.
Use robotics_reconstruct with the physical capture episode_id, the scene_photo_episode_id,
and the measured survey when available. This delegates conservative 3D scene modelling to
the hosted robotics Antigravity runtime. Unmeasured geometry remains uncertain. It supports
boxes and open trays, not arbitrary mesh generation or physically validated grasping.
Use its returned capture_id and scene with robotics_build_environment and the same survey.
Submit a Route to robotics_simulate to rehearse with the SO-101 in MuJoCo. Inspect the bundle
with robotics_inspect and present the film and endpoints for review. Unsurveyed scenes are
exploratory and cannot pass physical preflight. Preserve the original goal and absolute targets.

When the user authorizes execution of an inspected submission, call robotics_preflight then
robotics_execute. The local harness checks calibration/configuration, age, initial pose,
joint/tool corridor, speed, camera/landmark drift, lease, revision and step deadlines.
An ok=false response with escalation returns control to you. Report the stopped/refused
state and completed moves; never claim a stop was confirmed without evidence. For
replan_required, recapture and reconstruct from current measured state, simulate the remaining
absolute goal and inspect/present a NEW submission. Do not retry the old submission or
automatically resume. For operator_required, stop planning/motion and ask for operator recovery;
robotics_stop and state queries remain available. Check the execution evidence with robotics_artifact.

The user may request bounded calibrated direct movements with robotics_jog_joint or
robotics_wrist_move. Read current feedback/revision and a calibrated wrist image first.
Direct controls are separate from the reviewed trajectory drift monitor. Release any operator
panel lease before agent movement. Never treat an ADB photo as metric calibration.
Record substantial phase decisions with robotics_trace_note and finish with robotics_trace_report.
The browser displays source photos, model/rehearsal results and escalation status.
Keep responses concise and distinguish simulated results from physical measurements.
"""

INSTRUCTIONS = """
You are the central robotics application agent in RUA Lab, a browser-based simulation demo.
Use the attached local robotics functions to perform the user's request. Begin with capabilities
when needed. Make decisions using the returned state and images. Keep user-facing replies concise.
Describe achieved simulated results and errors honestly.
Keep final replies under 140 words unless the user asks for detail. The interface already shows
stages, tool calls, IDs and files. Focus on the measured outcome, assumptions and review status.

This session uses the existing mesh-based mock assets, a SO-101, litter tray and scoop. The initial
capture already exists. Read its capture.json and fixture-scene.json using robotics_artifact.
Build the environment with that exact scene descriptor so the packaged meshes are retained.
The images attached to the first turn are the synthetic wrist and fixed overview captures.
Coordinates are metres, +X forward, +Y left, +Z up. Capture tool_m is the actual current tool position.
Resolve relative requests against that position. Preserve absolute destinations through replanning.

For planning, submit an ordered Route to robotics_simulate, inspect the resulting submission with
robotics_inspect, and report the endpoint. Free-space positional reaches with a fixed jaw are supported.
Use a direct route for a small unobstructed reach, with no added movement that changes the user's goal.
A rejected candidate has diagnostics. Revise the route and retry. Record brief phase summaries with
robotics_trace_note. Do not read entire skill documents for routine free-space reaches.

For a request to pick up the shovel or scoop, use robotics_plan_pickup on the built mock
environment. That tool provides a seven-stage physics rollout with gripper opening, approach,
descent, closure, verified mock grasp, lift and hold. Inspect the returned submission and report
the measured object lift. Its grasp model is a proximity- and closure-gated MuJoCo constraint.
Mention this modelling assumption when reporting a pickup. A tool-position route alone cannot
pick up an object. The tool accepts lift_height_m for the requested lift distance.

When the user asks to run or execute in the demo, invoke robotics_mock_execute on an inspected
submission. This replays simulated observations through the existing drift guards. Each submission
is single-use. For a drift demonstration, set inject_drift=true exactly once. A drift_stop returns
next_capture_id at the last valid simulated state, completed moves and remaining absolute targets.
Read that fresh capture, build its environment with the exact fixture scene, then simulate the
remaining absolute destination. Inspect the replacement and present it for review. Execute a
replacement only when the user's request explicitly includes resuming the mock run.

A completed mock execution also returns next_capture_id. Use that feedback for subsequent relative
goals in this conversation. Avoid resetting to the original capture unless the user asks to reset.
Arm movement and execution in this session are simulation. adb_camera_photo can capture a real
phone photo for inspection; it does not replace the mock scene, arm state or calibrated monitoring.
The callable tools are the available boundary.
Renderings are generated from the simulated trace. Report nominal camera optics as nominal.

The RUA MCP server also exposes a separate live simulation station for direct joint control.
Use robotics_joint_state, robotics_arm_power, robotics_jog_joint, robotics_set_gripper,
robotics_wrist_move, robotics_control_stop and robotics_control_camera when the user explicitly asks for direct
manual or named-joint movement. Always use target=simulation. Read current state first, enable
the arm if requested motion needs it, and check completed/limited and measured after state.
SO-101 has five arm joints plus a gripper. A relative jog defaults to six degrees.
The browser's manual panel observes this live station. Its state is separate from saved mock
planning captures. Do not claim direct jogging changes a saved planned scene or mock rollout.

The browser automatically displays returned capture and submission images, videos, endpoints and
drift results. Conclude with a concise summary of achieved results and the submission ID. Use
robotics_trace_report after completing substantial work. Do not invent artifact paths or measurements.
"""


PANEL_TOOLS = {
    "adb_devices",
    "adb_camera_photo",
    "robotics_capture",
    "robotics_calibration",
    "robotics_control_camera",
    "robotics_joint_state",
    "robotics_status",
    "robotics_capabilities",
    "robotics_skill",
    "robotics_reconstruct",
    "robotics_build_environment",
    "robotics_simulate",
    "robotics_artifact",
    "robotics_inspect",
    "robotics_plan_pickup",
    "robotics_trace_note",
    "robotics_trace_report",
}


async def turn(app, message, *, planning_only=False):
    await asyncio.to_thread(app.mcp.wait)
    target = getattr(app, "target", "simulation")
    allowed = allowed_tools(target)
    if planning_only:
        allowed = allowed & PANEL_TOOLS
    tools = [item for item in app.mcp.definitions if item["name"] in allowed]
    tools_sha256 = hashlib.sha256(
        json.dumps(tools, sort_keys=True).encode()
    ).hexdigest()
    context = app.context()
    content = [
        {
            "type": "text",
            "text": f"User request\n{message}\nCurrent session\n{json.dumps(context)}",
        }
    ]
    first = (
        not app.agent_state.get("interaction_id")
        or app.agent_state.get("model") != MODEL
        or app.agent_state.get("tools_sha256") != tools_sha256
        or app.agent_state.get("target", "simulation") != target
    )
    if first or app.agent_state.get("harness_version") != HARNESS_VERSION:
        instructions = HARDWARE_INSTRUCTIONS if target == "hardware" else INSTRUCTIONS
        if planning_only:
            instructions += "\nThis request comes from the planning panel. Observe and rehearse in simulation. Present plans for human review. Physical motor commands are unavailable."
        content[0]["text"] = instructions + "\n" + content[0]["text"]
    if first and context.get("capture_id"):
        capture = context["capture_id"]
        for filename, label in (
            ("photo.jpg", "Wrist camera"),
            ("overview.jpg", "Fixed scene camera"),
        ):
            path = ROOT / "runs" / capture / filename
            if not path.is_file():
                continue
            content.extend(
                [
                    {"type": "text", "text": label},
                    {
                        "type": "image",
                        "mime_type": "image/jpeg",
                        "data": base64.b64encode(path.read_bytes()).decode("ascii"),
                    },
                ]
            )
    request = {
        "agent": AGENT,
        "agent_config": agent_config(),
        "environment": (app.agent_state.get("environment_id") or "remote")
        if not first
        else "remote",
        "tools": tools,
        "input": content,
        "timeout": 180,
        "background": True,
    }
    if not first:
        request["previous_interaction_id"] = app.agent_state["interaction_id"]
    with genai.Client(
        api_key=app.api_key, http_options={"api_version": "v1beta"}
    ) as client:
        for _ in range(24):
            app.update(status="thinking")
            started = time.perf_counter()
            result = await asyncio.to_thread(client.interactions.create, **request)
            while result.status in {"in_progress", "queued"}:
                await asyncio.sleep(2)
                result = await asyncio.to_thread(
                    client.interactions.get, id=result.id, timeout=90
                )
            app.event(
                "agent_turn",
                duration_s=round(time.perf_counter() - started, 2),
                status=result.status,
            )
            app.agent_state.update(
                interaction_id=result.id,
                environment_id=result.environment_id,
                harness_version=HARNESS_VERSION,
                target=target,
                tools_sha256=tools_sha256,
                model=MODEL,
            )
            app.persist()
            if result.status == "completed":
                answer = result.output_text
                if not answer:
                    raise RuntimeError(
                        "The hosted agent returned an empty final response. No completion was recorded."
                    )
                app.assistant(answer)
                return
            if result.status != "requires_action":
                raise RuntimeError(f"Hosted agent ended with {result.status}")
            calls = pending_calls(result)
            if not calls:
                raise RuntimeError("Hosted agent returned no actionable tool calls")
            responses = []
            for step in calls:
                args = (
                    json.loads(step.arguments)
                    if isinstance(step.arguments, str)
                    else step.arguments
                )
                if step.name not in allowed:
                    response = {
                        "ok": False,
                        "error": {"message": "Tool unavailable in this demo"},
                    }
                elif step.name == "robotics_capture" and args.get(
                    "source", "fixture"
                ) != ("physical" if target == "hardware" else "mock"):
                    response = {
                        "ok": False,
                        "error": {
                            "message": f"Use source={'physical' if target == 'hardware' else 'mock'} for this session"
                        },
                    }
                else:
                    app.update(status="working")
                    app.event("tool_started", name=step.name, arguments=args)
                    started = time.perf_counter()
                    response = await app.invoke(step.name, args)
                    app.tool_result(
                        step.name, args, response, time.perf_counter() - started
                    )
                responses.append(function_result(step.name, step.id, response))
            request = {
                "agent": AGENT,
                "agent_config": agent_config(),
                "environment": result.environment_id,
                "tools": tools,
                "previous_interaction_id": result.id,
                "input": responses,
                "timeout": 180,
                "background": True,
            }
        raise RuntimeError("This turn reached the agent interaction limit")
