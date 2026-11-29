"""One validated tool catalog shared by MCP, CLI and custom agent adapters."""

import time
import uuid

from typing import Literal

from pydantic import Field

from application.contracts import Contract, Reconstruction, Route, Survey, SPEED


class Empty(Contract):
    pass


class ControlTarget(Contract):
    target: Literal["simulation", "hardware"] = "simulation"


class ArmPowerInput(ControlTarget):
    enabled: bool


class WristMoveInput(ControlTarget):
    direction: Literal["up", "down", "left", "right", "cw", "ccw", "raise", "lower"]
    duration_s: float = Field(gt=0, le=2)
    expected_revision: int = Field(ge=0)


class JointJogInput(ControlTarget):
    joint: Literal[
        "shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"
    ]
    direction: Literal["positive", "negative"]
    degrees: float = Field(default=6, gt=0, le=360)
    max_joint_speed: float = Field(default=SPEED, gt=0, le=SPEED)
    expected_revision: int | None = Field(default=None, ge=0)


class GripperInput(ControlTarget):
    opening: float = Field(ge=0, le=1)
    max_joint_speed: float = Field(default=SPEED, gt=0, le=SPEED)
    expected_revision: int | None = Field(default=None, ge=0)


class ControlCameraInput(ControlTarget):
    camera: Literal["overview", "wrist"] = "overview"


class CaptureInput(Contract):
    source: Literal["fixture", "physical", "mock"] = "fixture"
    camera: str = "wrist"
    overview_camera: str | None = None


class EpisodeInput(Contract):
    episode_id: str = Field(pattern=r"^[A-Za-z0-9][A-Za-z0-9_-]*$")


class AdbPhotoInput(Contract):
    serial: str | None = Field(default=None, min_length=1, max_length=200)
    warmup_seconds: float = Field(default=3, ge=0, le=15)
    timeout_seconds: float = Field(default=20, ge=1, le=60)


class ReconstructInput(EpisodeInput):
    scene_photo_episode_id: str | None = Field(
        default=None, pattern=r"^[A-Za-z0-9][A-Za-z0-9_-]*$"
    )
    survey: Survey | None = None


class BuildInput(EpisodeInput):
    scene: Reconstruction
    survey: Survey | None = None


class SimulateInput(EpisodeInput):
    goal: str = Field(min_length=1, max_length=8000)
    route: Route


class PickupInput(EpisodeInput):
    goal: str = Field(min_length=1, max_length=8000)
    lift_height_m: float = Field(default=0.08, ge=0.04, le=0.15)


class MockExecuteInput(EpisodeInput):
    inject_drift: bool = False


class ArtifactInput(EpisodeInput):
    name: str = Field(pattern=r"^[A-Za-z0-9][A-Za-z0-9_.-]*$")


class TraceNoteInput(Contract):
    phase: str = Field(min_length=1, max_length=100)
    summary: str = Field(min_length=1, max_length=4000)


class SkillInput(Contract):
    name: str = Field(pattern=r"^[a-z][a-z0-9-]*$")


# name -> input contract, description, read-only
TOOLS = {
    "adb_devices": (
        Empty,
        "List Android ADB transports, USB status and authorization state for the exocentric scene camera.",
        True,
    ),
    "adb_camera_photo": (
        AdbPhotoInput,
        "Take a fresh camera photo from the authorized USB Android phone. Return an immutable scene-photo episode, original image and inline preview. Scene context only: not synchronized wrist telemetry or a calibrated execution monitor.",
        False,
    ),
    "robotics_reconstruct": (
        ReconstructInput,
        "Delegate 3D scene reconstruction to the hosted Antigravity robotics runtime using a captured SO-101 state and optional ADB exocentric photo. Return validated conservative box/open-tray geometry, uncertainty and provenance. Supply the returned scene with capture_id to robotics_build_environment; physical eligibility still requires a measured survey.",
        False,
    ),
    "robotics_calibration": (
        ControlTarget,
        "Read accepted wrist intrinsics, distortion and camera-to-tool transform for target=hardware. Includes camera source, resolution and validation residuals. Physical calibration is never applied to simulation; workspace landmarks still require a survey.",
        True,
    ),
    "robotics_control_camera": (
        ControlCameraInput,
        "Capture the selected RUA station's overview or wrist camera as a JPEG. Defaults to simulation. The live image is returned as MCP image content.",
        True,
    ),
    "robotics_control_stop": (
        ControlTarget,
        "Stop and hold the selected RUA arm immediately. Defaults to simulation. Confirm the returned stop result.",
        False,
    ),
    "robotics_joint_state": (
        ControlTarget,
        "Read named SO-101 joints in degrees, calibrated limits, gripper opening and arm mode from the selected RUA station. The six control channels are five arm joints plus the gripper.",
        True,
    ),
    "robotics_arm_power": (
        ArmPowerInput,
        "Enable torque to hold the current pose or disable torque on the selected RUA station. Hardware power changes require user authorization.",
        False,
    ),
    "robotics_wrist_move": (
        WristMoveInput,
        "Continuously jog the enabled SO-101 for up to two seconds through the same RUA stream as the wrist control panel. Up/down/left/right are camera-relative, cw/ccw roll the wrist, raise/lower use base Z. Read current revision first. Returns measured endpoints and stop record. Physical motion requires user authorization.",
        False,
    ),
    "robotics_jog_joint": (
        JointJogInput,
        "Jog one named SO-101 arm joint in the positive or negative calibrated direction by an angle in degrees (default 6). Uses the RUA SDK, a control lease, current measured state, revision fencing and calibrated limits. Requires an enabled arm. Hardware movement requires user authorization. Joint speed is in rad/s.",
        False,
    ),
    "robotics_set_gripper": (
        GripperInput,
        "Set the sixth SO-101 control channel, the gripper, from 0 closed to 1 open through the RUA SDK. Requires an enabled arm. Hardware movement requires user authorization. Speed is in rad/s.",
        False,
    ),
    "robotics_trace_note": (
        TraceNoteInput,
        "Record a timestamped progress or decision summary in the active trace session.",
        False,
    ),
    "robotics_trace_report": (
        Empty,
        "Render the timestamped trace timeline and return elapsed times and activity durations.",
        False,
    ),
    "robotics_capabilities": (
        Empty,
        "Describe workflow, units, limits, scene/route schemas and installed skills.",
        True,
    ),
    "robotics_skill": (
        SkillInput,
        "Read an installed robotics skill and locate its supporting scripts.",
        True,
    ),
    "robotics_status": (
        Empty,
        "Read physical RUA station state and available cameras without motion.",
        True,
    ),
    "robotics_capture": (
        CaptureInput,
        "Save a mesh-based mock workspace, synthetic fixture or fresh physical photo and telemetry. Return capture episode ID.",
        False,
    ),
    "robotics_build_environment": (
        BuildInput,
        "Build a calibrated local MuJoCo environment from captured state and agent-supplied scene JSON. Return environment episode ID.",
        False,
    ),
    "robotics_simulate": (
        SimulateInput,
        "Rehearse an agent-supplied route in a saved environment and render a review. Return submission ID or rejection diagnostics.",
        False,
    ),
    "robotics_plan_pickup": (
        PickupInput,
        "Plan and simulate a staged scoop pickup in the mesh-based mock environment. Includes approach, open, descend, close, grasp verification, lift and hold. Uses an explicitly modelled proximity- and closure-gated MuJoCo grasp constraint. Returns reviewable RUA-style gripper actions, camera film, drift waypoints and measured object lift.",
        False,
    ),
    "robotics_mock_execute": (
        MockExecuteInput,
        "Replay a reviewed fixture submission through simulated telemetry and the local drift monitor. Optionally inject tool drift. Return completion or a stopped state with a fresh recovery capture. This tool operates on fixture data.",
        False,
    ),
    "robotics_artifact": (
        ArtifactInput,
        "Read episode text/JSON or a JPEG/PNG image. Other media return local file paths.",
        True,
    ),
    "robotics_inspect": (
        EpisodeInput,
        "Verify a saved submission's file hashes and trajectory consistency offline.",
        True,
    ),
    "robotics_preflight": (
        EpisodeInput,
        "Check a submission against live hardware state and scene without moving the arm.",
        True,
    ),
    "robotics_execute": (
        EpisodeInput,
        "Execute a reviewed submission on physical hardware under a RUA lease with drift monitoring. Requires user authorization for physical motion.",
        False,
    ),
    "robotics_stop": (
        Empty,
        "Request a physical RUA stop and hold. Check whether the station confirms it.",
        False,
    ),
}


def definitions():
    return [
        {
            "name": name,
            "description": description,
            "inputSchema": model.model_json_schema(),
            "annotations": {
                "readOnlyHint": read_only,
                "destructiveHint": name
                in {
                    "robotics_execute",
                    "robotics_stop",
                    "robotics_wrist_move",
                    "robotics_jog_joint",
                    "robotics_set_gripper",
                    "robotics_arm_power",
                    "robotics_control_stop",
                },
                "openWorldHint": name
                in {
                    "adb_devices",
                    "adb_camera_photo",
                    "robotics_reconstruct",
                    "robotics_joint_state",
                    "robotics_control_stop",
                    "robotics_control_camera",
                    "robotics_arm_power",
                    "robotics_wrist_move",
                    "robotics_jog_joint",
                    "robotics_set_gripper",
                    "robotics_status",
                    "robotics_capture",
                    "robotics_preflight",
                    "robotics_execute",
                    "robotics_stop",
                },
            },
        }
        for name, (model, description, read_only) in TOOLS.items()
    ]


async def call(name, arguments):
    from robotics_tools import operations, tracing

    call_id = uuid.uuid4().hex
    started = time.perf_counter()
    tracing.record(
        "tool_started",
        tool=name,
        call_id=call_id,
        episode_id=arguments.get("episode_id") if isinstance(arguments, dict) else None,
    )
    try:
        if name not in TOOLS:
            raise ValueError(f"Unknown robotics tool {name}")
        model, _, _ = TOOLS[name]
        params = model.model_validate(arguments)
        result = await getattr(operations, name)(params)
        tracing.record(
            "tool_completed",
            tool=name,
            call_id=call_id,
            duration_s=time.perf_counter() - started,
            episode_id=result.get("episode_id"),
        )
        return {"ok": True, "result": result, "trace_session": tracing.SESSION}
    except Exception as exc:
        tracing.record(
            "tool_failed",
            tool=name,
            call_id=call_id,
            duration_s=time.perf_counter() - started,
            error_type=type(exc).__name__,
            summary=str(exc),
        )
        response = {
            "ok": False,
            "error": {"type": type(exc).__name__, "message": str(exc)},
            "trace_session": tracing.SESSION,
        }
        if isinstance(exc, operations.ExecutionEscalation):
            response["escalation"] = exc.escalation
            tracing.record("orchestrator_escalation", **exc.escalation)
        return response
    except BaseException:
        tracing.record(
            "tool_cancelled",
            tool=name,
            call_id=call_id,
            duration_s=time.perf_counter() - started,
        )
        raise
