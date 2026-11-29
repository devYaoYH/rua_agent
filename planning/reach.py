"""Use the station's IK and configured geometry to generate two settled reaches."""

from hebbian_rua.client.contract.station_api import (
    ActionSequenceMove,
    ActionSequencePoseMovement,
    ActionSequenceRequest,
    ActionSequenceStep,
    PreviewRefused,
    ProjectedPoseOutcome,
    QuaternionOrientation,
)
from hebbian_rua.client.station_client import Arm

# World coordinates in metres. The arm base sits on the tabletop at z=0.
TARGETS = ([0.22, 0.0, 0.16], [0.22, 0.025, 0.16])
SPEED = 0.25  # rad/s


async def plan_reaches(arm: Arm) -> ActionSequenceRequest:
    steps = []
    for position in TARGETS:
        preview = await arm.preview_pose(position, max_joint_speed=SPEED)
        if isinstance(preview, PreviewRefused):
            raise ValueError(f"Preview refused for {position}: {preview.detail}")
        outcome = preview.outcome
        if not isinstance(outcome, ProjectedPoseOutcome) or not outcome.within_tolerance:
            raise ValueError(f"Unreachable target {position}: {outcome}")
        goal = ActionSequencePoseMovement(
            position=position,
            orientation=QuaternionOrientation(quaternion=outcome.pose.quaternion),
        )
        steps.append(ActionSequenceStep(arms={
            arm.name: ActionSequenceMove(goal=goal, max_joint_speed=SPEED)
        }))
    return ActionSequenceRequest(steps=steps)
