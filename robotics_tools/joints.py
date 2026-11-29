"""Direct named-joint control through the RUA SDK and its station leases."""

import asyncio
import math

from hebbian_rua import StationClient

from application.capture import HARDWARE, arm_feedback
from application.contracts import JOINTS, SPEED, calibrated_config, calibration
from hardware.execute import StopUnconfirmed

SIMULATION = "http://127.0.0.1:8892"


def endpoint(target):
    return SIMULATION if target == "simulation" else HARDWARE


def robot_name(target):
    if target == "simulation":
        return "so101-mujoco"
    serial, _ = calibration()
    if not serial:
        raise ValueError("Select the saved SO-101 calibration before hardware control")
    return f"so101-{serial}"


async def feedback(station, target):
    async with asyncio.timeout(5):
        return arm_feedback(await station.state(), robot_name(target))


def describe(arm, target):
    import json

    config = json.loads(calibrated_config().read_bytes())
    return {
        "target": target,
        "station": endpoint(target),
        "mode": arm.mode,
        "revision": arm.revision,
        "joints_degrees": dict(
            zip(JOINTS, map(math.degrees, arm.measured_joints), strict=True)
        ),
        "joint_limits_degrees": {
            joint: [math.degrees(lower), math.degrees(upper)]
            for joint, lower, upper in zip(
                JOINTS, config["lower_limits"], config["upper_limits"], strict=True
            )
        },
        "gripper_opening": arm.gripper_opening,
        "tool_m": list(arm.tool.position),
        "control_channels": [*JOINTS, "gripper"],
        "maximum_joint_speed_rad_s": SPEED,
    }


async def state(params):
    async with StationClient(server=endpoint(params.target)) as station:
        return describe(await feedback(station, params.target), params.target)


async def power(params):
    async with StationClient(server=endpoint(params.target)) as station:
        arm = await feedback(station, params.target)
        operation = (
            station.arm("arm").enable if params.enabled else station.arm("arm").disable
        )
        async with asyncio.timeout(10):
            result = await operation(expected_revision=arm.revision)
        return {
            "completed": result.completed,
            "outcome": result.outcome.value,
            "detail": result.detail,
            "command": result.record.model_dump(mode="json"),
            "state": describe(await feedback(station, params.target), params.target),
        }


def target_joints(arm, params):
    import json

    config = json.loads(calibrated_config().read_bytes())
    joints = list(arm.measured_joints)
    index = JOINTS.index(params.joint)
    delta = math.radians(params.degrees) * (1 if params.direction == "positive" else -1)
    joints[index] += delta
    if (
        not config["lower_limits"][index]
        <= joints[index]
        <= config["upper_limits"][index]
    ):
        raise ValueError(f"{params.joint} target exceeds its calibrated joint limits")
    return joints, delta


async def stop(station):
    try:
        async with asyncio.timeout(3):
            result = await station.arm("arm").stop()
            if not result.completed:
                raise RuntimeError(result.detail)
    except BaseException as exc:
        raise StopUnconfirmed(f"RUA stop could not be confirmed: {exc}") from exc


async def move(params, gripper=False):
    async with StationClient(server=endpoint(params.target)) as station:
        async with station.holding_lease("MCP direct joint control") as lease:
            before = await feedback(station, params.target)
            if before.mode != "holding":
                raise ValueError(
                    "The arm must be enabled and holding before direct movement"
                )
            if (
                params.expected_revision is not None
                and params.expected_revision != before.revision
            ):
                raise ValueError("Arm revision changed since the supplied observation")
            goal, delta = (None, 1.5) if gripper else target_joints(before, params)
            moving = lease.arm("arm")
            try:
                async with asyncio.timeout(
                    10 + 2 * abs(delta) / params.max_joint_speed
                ):
                    if gripper:
                        result = await moving.set_gripper(
                            params.opening,
                            max_joint_speed=params.max_joint_speed,
                            expected_revision=before.revision,
                        )
                    else:
                        result = await moving.move_to_joints(
                            goal,
                            max_joint_speed=params.max_joint_speed,
                            expected_revision=before.revision,
                        )
                after = await feedback(station, params.target)
            except BaseException:
                await stop(station)
                raise
            return {
                "completed": result.completed,
                "limited": result.was_limited,
                "outcome": result.outcome.value,
                "detail": result.detail,
                "command": result.record.model_dump(mode="json"),
                "before": describe(before, params.target),
                "after": describe(after, params.target),
                "requested": {"opening": params.opening}
                if gripper
                else {
                    "joint": params.joint,
                    "direction": params.direction,
                    "degrees": params.degrees,
                    "destination_degrees": list(map(math.degrees, goal)),
                },
            }
