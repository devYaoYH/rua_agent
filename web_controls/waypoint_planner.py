"""Read-only waypoint capture and RUA planning. Never acquires a motor lease."""

import math
import time

from hebbian_rua.client.contract.station_api import (
    ActionSequenceJointsMovement, ActionSequenceMove, ActionSequenceRequest,
    ActionSequenceStep, ActionSequenceWaypoint, QuaternionOrientation,
)

from .gemini_bridge import GateError, require_fresh, require_unchanged

MAX_WAYPOINTS = 24


def vector(value, length, name):
    if (not isinstance(value, list) or len(value) != length
            or any(type(x) not in (int, float) or not math.isfinite(x) for x in value)):
        raise GateError(f"{name} needs {length} finite numbers.")
    return [float(x) for x in value]


def validate_waypoints(value):
    if not isinstance(value, list) or not 2 <= len(value) <= MAX_WAYPOINTS:
        raise GateError(f"Preview needs 2–{MAX_WAYPOINTS} waypoints.")
    points = []
    for i, item in enumerate(value):
        if not isinstance(item, dict):
            raise GateError("Invalid waypoint.")
        position = vector(item.get("position_mm"), 3, f"Waypoint {i+1} position")
        quaternion = vector(item.get("quaternion"), 4, f"Waypoint {i+1} orientation")
        if max(map(abs, position)) > 2000:
            raise GateError("Waypoint coordinates must be within ±2000 mm.")
        if abs(math.sqrt(sum(x*x for x in quaternion))-1) > .001:
            raise GateError("Waypoint orientation must be a unit quaternion.")
        points.append(dict(position_mm=position, quaternion=quaternion))
    return points


def capture(arm, robot):
    require_fresh(arm)
    if arm.mode.value not in ("holding", "disabled") or not arm.tool:
        raise GateError("Capture needs a stationary arm with a measured tool pose.")
    return dict(source="measured", robot=robot, revision=arm.revision,
                sampled_unix_nano=str(arm.sampled_unix_nano.root),
                captured_unix_ms=int(time.time()*1000),
                position_mm=[p*1000 for p in arm.tool.position],
                quaternion=list(arm.tool.quaternion), joints_rad=list(arm.measured_joints),
                gripper_opening=arm.gripper_opening)


async def preview(station, arm, points, speed):
    """Check IK at each waypoint and compile one continuous move, without starting it.

    Compilation is structural. It does not validate the swept path or produce
    the controller's timed interpolation. The UI draws only waypoint polylines.
    """
    points = validate_waypoints(points)
    if type(speed) not in (int, float) or not math.isfinite(speed) or not 1 <= speed <= 5:
        raise GateError("Preview speed must be 1–5 degrees/second.")
    start = capture(arm, None)
    projections, joints = [], []
    options = dict(max_joint_speed=math.radians(speed), max_joint_acceleration=.5,
                   max_joint_jerk=1.)
    for index, point in enumerate(points):
        answer = await station.arm("arm").preview_pose(
            [p/1000 for p in point["position_mm"]],
            QuaternionOrientation(quaternion=point["quaternion"]), **options)
        outcome = getattr(answer, "outcome", None)
        if outcome is None or outcome.kind != "projected" or not outcome.within_tolerance:
            raise GateError(f"Waypoint {index+1}: RUA refused or returned an approximate pose. Edit this waypoint.")
        pose = outcome.pose
        joints.append(list(pose.joints))
        projections.append(dict(position_mm=[v*1000 for v in pose.position],
                                quaternion=list(pose.quaternion), joints_rad=list(pose.joints)))
    # Preserve the captured orientation and let native IK/compilation enforce
    # the configured model. No clamping or calibration changes.
    source = ActionSequenceRequest(expected_revisions={"arm":arm.revision}, steps=[
        ActionSequenceStep(arms={"arm":ActionSequenceMove(
            goal=ActionSequenceJointsMovement(joints=joints[-1]),
            waypoints=[ActionSequenceWaypoint(at={"kind":"joints", "joints":q}) for q in joints[:-1]],
            **options)})])
    result = await station.compile_action_sequence(source)
    if result.kind != "compiled":
        raise GateError("RUA compilation refused: " + "; ".join(d.detail for d in result.diagnostics))
    current = await station.arm("arm").state()
    require_unchanged(arm, current)
    return dict(status="waypoints_checked", start=start, waypoints=projections,
                source=source.model_dump(mode="json"),
                diagnostics=[d.model_dump(mode="json") for d in result.artifact.diagnostics],
                validation_scope="Waypoint IK and structural compilation only. Swept clearance, contact, and timed controller interpolation are not verified.",
                execution_available=False)
