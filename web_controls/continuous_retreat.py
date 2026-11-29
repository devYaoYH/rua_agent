"""Prepare one upward transit with moving waypoints, without moving hardware."""

import math

from hebbian_rua.client.contract.station_api import (
    ActionSequenceJointsMovement, ActionSequenceMove, ActionSequenceRequest,
    ActionSequenceStep, ActionSequenceWaypoint,
)


async def prepare_retreat(station, arm, height_mm, options):
    if not arm.tool or not 10 < height_mm <= 150:
        raise ValueError("Retreat requires a measured pose and 10–150 mm upward travel.")
    joints, previews = [], []
    previous = arm.measured_joints
    # These are planning samples, not individually executed stop-and-go moves.
    count = math.ceil(height_mm / 10)
    for index in range(1, count + 1):
        target = list(arm.tool.position)
        target[2] += height_mm * index / count / 1000
        preview = await station.arm("arm").preview_pose(target, None, **options)
        previews.append(preview.model_dump(mode="json"))
        if not hasattr(preview, "outcome") or preview.outcome.kind != "projected" or not preview.outcome.within_tolerance:
            raise ValueError("Retreat has an unreachable or approximate planning sample.")
        current = preview.outcome.pose.joints
        if (max(abs(a-b) for a,b in zip(previous, current)) > math.radians(15)
                or max(abs(a-b) for a,b in zip(arm.measured_joints, current)) > math.radians(60)):
            raise ValueError("Retreat would change IK branch or exceed its joint excursion bound.")
        joints.append(current)
        previous = current
    request = ActionSequenceRequest(expected_revisions={"arm": arm.revision}, steps=[
        ActionSequenceStep(arms={"arm": ActionSequenceMove(
            goal=ActionSequenceJointsMovement(joints=joints[-1]),
            waypoints=[ActionSequenceWaypoint(at={"kind":"joints", "joints": q}) for q in joints[:-1]],
            **options)})])
    compiled = await station.compile_action_sequence(request)
    if compiled.kind != "compiled":
        raise ValueError("Continuous retreat refused: " + "; ".join(d.detail for d in compiled.diagnostics))
    return compiled.artifact, previews
