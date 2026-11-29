"""Execute the explicitly authorized first lift and return through RUA."""

import asyncio
import argparse
import json
import math
import signal
import time
import sys
from datetime import datetime, timezone
from pathlib import Path

from hebbian_rua.client.contract.station_api import (
    ActionSequenceJointsMovement,
    ActionSequenceMove,
    ActionSequenceRequest,
    ActionSequenceStep,
)
from hebbian_rua.client.station_client import StationClient
from hebbian_rua.client.station_types import CommandRecord, CommandRefused


ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
parser = argparse.ArgumentParser()
parser.add_argument("--plan", default="first-lift-plan.json")
parser.add_argument("--name", default="stage-first-lift")
args = parser.parse_args()
PLAN_PATH = ROOT / args.plan
RESULT_PATH = ROOT / f"{args.name}-result.json"
PHOTO_PATH = ROOT / f"{args.name}.jpg"
ROBOT = "so101-5B7B015191"
SPEED = 0.15
ACCEL = 0.25
JERK = 0.8
ABORT_SIGNAL = False


def signal_handler(_signum, _frame):
    global ABORT_SIGNAL
    ABORT_SIGNAL = True


def distance(a, b):
    return max(abs(x - y) for x, y in zip(a, b))


def compact(arm):
    return {
        "arm": arm.arm,
        "mode": str(arm.mode),
        "fault": arm.fault,
        "interlocks": [str(value) for value in arm.interlocks],
        "active_trip": arm.active_trip.model_dump(mode="json") if arm.active_trip else None,
        "active_command": arm.active_command.model_dump(mode="json") if arm.active_command else None,
        "revision": arm.revision,
        "measured_joints": arm.measured_joints,
        "gripper_opening": arm.gripper_opening,
        "tool_position": arm.tool.position if arm.tool else None,
        "tool_quaternion_xyzw": arm.tool.quaternion if arm.tool else None,
        "sampled_unix_nano": str(arm.sampled_unix_nano),
    }


def result_record(result):
    return result.record.model_dump(mode="json")


def assert_clean_disabled(state, plan):
    if state.robot != ROBOT:
        raise RuntimeError(f"Wrong robot identity: {state.robot!r}")
    if [a.arm for a in state.arms] != ["arm"]:
        raise RuntimeError("Unexpected arm mapping")
    arm = state.arms[0]
    if arm.mode != "disabled":
        raise RuntimeError(f"Arm is not disabled: {arm.mode}")
    if arm.fault or arm.interlocks or arm.active_trip or arm.active_command:
        raise RuntimeError("Fault, interlock, trip, or active command present")
    if distance(arm.measured_joints, plan["start_joints"]) > 0.025:
        raise RuntimeError("Actual joints are outside 0.025 rad plan-start tolerance")
    if abs(arm.gripper_opening - plan["jaw_fraction"]) > 0.03:
        raise RuntimeError("Jaw opening is outside 0.03 plan tolerance")
    return arm


def require_success(result, label):
    if not result.completed or result.was_limited:
        raise RuntimeError(
            f"{label} not accepted as complete and unlimited: "
            f"outcome={result.outcome.value}, limited={result.was_limited}, "
            f"detail={result.detail}"
        )


async def main():
    global ABORT_SIGNAL
    signal.signal(signal.SIGINT, signal_handler)
    signal.signal(signal.SIGTERM, signal_handler)
    plan = json.loads(PLAN_PATH.read_text())
    start = plan["start_joints"]
    goal = plan["goal_joints"]
    waypoints = plan.get("waypoints", [goal])
    return_points = list(reversed(waypoints[:-1])) + [start]
    if any(abs(start[i] - waypoints[0][i]) > 1e-8 for i in (0, 4)):
        raise RuntimeError("Initial lift changes shoulder_pan or wrist_roll")
    if any(abs(start[4] - wp[4]) > 1e-8 for wp in waypoints):
        raise RuntimeError("View stage changes wrist_roll")
    if any(abs(start[i] - wp[i]) > 0.6500001 for wp in waypoints for i in range(5)):
        raise RuntimeError("Plan exceeds the authorized elbow/wrist change")

    report = {
        "started_at_utc": datetime.now(timezone.utc).isoformat(),
        "robot": ROBOT,
        "plan_path": str(PLAN_PATH),
        "preflight": None,
        "compilation": None,
        "commands": [],
        "actual_before": None,
        "actual_lift": None,
        "actual_park": None,
        "photo": None,
        "outcome": "started",
        "errors": [],
    }
    enabled = False
    parked = False
    home = None

    async with asyncio.timeout(60):
        async with StationClient("http://127.0.0.1:8792") as station:
            await station.connect()
            current = await station.state()
            arm_state = assert_clean_disabled(current, plan)
            home = arm_state.measured_joints.copy()
            report["actual_before"] = compact(arm_state)
            report["preflight"] = {
                "passed": True,
                "joint_error_rad": distance(arm_state.measured_joints, start),
                "jaw_error": abs(arm_state.gripper_opening - plan["jaw_fraction"]),
            }

            move_out = ActionSequenceMove(
                goal=ActionSequenceJointsMovement(joints=goal, max_joint_speed=SPEED),
                max_joint_speed=SPEED,
                max_joint_acceleration=ACCEL,
                max_joint_jerk=JERK,
            )
            move_back = ActionSequenceMove(
                goal=ActionSequenceJointsMovement(joints=start, max_joint_speed=SPEED),
                max_joint_speed=SPEED,
                max_joint_acceleration=ACCEL,
                max_joint_jerk=JERK,
            )
            compiled = await station.compile_action_sequence(
                ActionSequenceRequest(
                    expected_revisions={"arm": arm_state.revision},
                    steps=[ActionSequenceStep(arms={"arm": ActionSequenceMove(
                        goal=ActionSequenceJointsMovement(joints=wp),max_joint_speed=SPEED,
                        max_joint_acceleration=ACCEL,max_joint_jerk=JERK)})
                        for wp in waypoints+return_points],
                )
            )
            report["compilation"] = compiled.model_dump(mode="json")
            if not hasattr(compiled, "artifact"):
                report["outcome"] = "compile_rejected_no_enable"
                return report
            print("Preflight and native outbound/return compile passed.", flush=True)

            try:
                async with station.holding_lease("wrist calibration first lift") as lease:
                    arm = station.arm("arm")
                    enable_result = await arm.enable(expected_revision=arm_state.revision)
                    report["commands"].append({"stage": "enable", "record": result_record(enable_result)})
                    require_success(enable_result, "Enable")
                    enabled = True
                    print("Enable completed; arm is holding at start pose.", flush=True)

                    live = await station.state()
                    arm_state = live.arms[0]
                    if arm_state.mode != "holding" or arm_state.fault or arm_state.interlocks:
                        raise RuntimeError("Enable did not leave arm cleanly enabled")

                    for wp in waypoints:
                        arm_state=(await station.state()).arms[0]
                        move_result = await lease.arm("arm").move_to_joints(
                            wp,max_joint_speed=SPEED,max_joint_acceleration=ACCEL,
                            max_joint_jerk=JERK,expected_revision=arm_state.revision)
                        report["commands"].append({"stage": "lift", "record": result_record(move_result)})
                        require_success(move_result, "Lift")
                    print("Lift command completed; settling for feedback and photo.", flush=True)
                    await asyncio.sleep(0.4)
                    lift_state = await station.state()
                    report["actual_lift"] = compact(lift_state.arms[0])

                    try:
                        from application.capture import photo

                        jpeg, captured = await photo(station, "usb:0")
                        report["photo"] = {
                            "path": str(PHOTO_PATH),
                            "captured_unix_seconds": captured,
                            "bytes": len(jpeg),
                        }
                        PHOTO_PATH.write_bytes(jpeg)
                    except Exception as exc:
                        report["photo"] = {"error": f"{type(exc).__name__}: {exc}"}

                    if ABORT_SIGNAL:
                        raise KeyboardInterrupt("Signal requested cleanup")
            except BaseException as exc:
                report["errors"].append(f"{type(exc).__name__}: {exc}")

            latest = await station.state()
            actual = latest.arms[0]
            enabled = enabled or actual.mode in ("enabled", "moving")
            if enabled:
                if actual.mode == "moving" or actual.active_command is not None:
                    report["errors"].append("Return skipped: active motion still reported")
                    stop_result = await station.arm("arm").stop(expected_revision=actual.revision)
                    report["commands"].append({"stage": "stop_on_active_motion", "record": result_record(stop_result)})
                else:
                    if (
                        distance(actual.measured_joints, start) > 0.01
                        or actual.tool is None
                        or actual.tool.position[2] >= 0.035
                    ):
                        try:
                            async with station.holding_lease("wrist calibration first lift return") as return_lease:
                                for wp in return_points:
                                    actual=(await station.state()).arms[0]
                                    back_result = await return_lease.arm("arm").move_to_joints(
                                        wp,max_joint_speed=SPEED,max_joint_acceleration=ACCEL,
                                        max_joint_jerk=JERK,expected_revision=actual.revision)
                                    report["commands"].append({"stage": "return", "record": result_record(back_result)})
                                    require_success(back_result, "Return")
                        except BaseException as exc:
                            report["errors"].append(f"Return failed: {type(exc).__name__}: {exc}")

                    await asyncio.sleep(0.4)
                    park_state = await station.state()
                    parked_arm = park_state.arms[0]
                    report["actual_park"] = compact(parked_arm)
                    at_start = distance(parked_arm.measured_joints, start) <= 0.035
                    low_enough = parked_arm.tool is not None and parked_arm.tool.position[2] < 0.035
                    parked = at_start and low_enough and parked_arm.mode in ("holding", "disabled")
                    if parked and parked_arm.mode == "holding":
                        disable_result = await station.arm("arm").disable(expected_revision=parked_arm.revision)
                        report["commands"].append({"stage": "disable_after_verified_park", "record": result_record(disable_result)})
                        require_success(disable_result, "Disable after verified park")
                        disabled_state = await station.state()
                        report["actual_park"] = compact(disabled_state.arms[0])
                        parked = disabled_state.arms[0].mode == "disabled"
                    if not parked:
                        report["errors"].append("Park verification failed; arm left enabled")
                        final_state = await station.state()
                        if final_state.arms[0].mode != "disabled":
                            stop_result = await station.arm("arm").stop(expected_revision=final_state.arms[0].revision)
                            report["commands"].append({"stage": "stop_after_park_failure", "record": result_record(stop_result)})

            report["outcome"] = "returned_and_disabled" if parked else "cleanup_unverified"
            report["finished_at_utc"] = datetime.now(timezone.utc).isoformat()
            RESULT_PATH.write_text(json.dumps(report, indent=2) + "\n")
            return report


if __name__ == "__main__":
    try:
        result = asyncio.run(main())
    except BaseException as exc:
        result = {
            "outcome": "exception_before_safe_report",
            "error": f"{type(exc).__name__}: {exc}",
            "finished_at_utc": datetime.now(timezone.utc).isoformat(),
        }
        RESULT_PATH.write_text(json.dumps(result, indent=2) + "\n")
        raise
    print(json.dumps(result, indent=2))
