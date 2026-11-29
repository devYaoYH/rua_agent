"""Capture timestamped station telemetry and the selected setup camera."""

import asyncio
import time

import numpy as np
from hebbian_rua import StationClient

from hebbian_rua.client.contract.station_api import ActionSequenceRequest
from control.sequence import compile_sequence
from application.contracts import (
    Capture,
    JOINTS,
    calibrated_config,
    calibration,
    digest,
)

HARDWARE = "http://127.0.0.1:8792"


def fresh(timestamp_ns, seconds):
    if (
        timestamp_ns is None
        or not -0.1 <= time.time() - int(timestamp_ns) / 1e9 <= seconds
    ):
        raise ValueError("Missing, stale or future-dated telemetry")


def arm_feedback(state, robot):
    if (
        state.robot != robot
        or state.joint_names != JOINTS
        or [a.arm for a in state.arms] != ["arm"]
    ):
        raise ValueError("Station identity or joint mapping changed")
    arm = state.arms[0]
    fresh(arm.sampled_unix_nano.root if arm.sampled_unix_nano else None, 0.5)
    if (
        arm.fault
        or arm.active_trip
        or arm.interlocks
        or arm.tool is None
        or arm.gripper_opening is None
    ):
        raise ValueError("Arm feedback unavailable or interlocked")
    if not np.isfinite(
        [*arm.measured_joints, *arm.tool.position, arm.gripper_opening]
    ).all():
        raise ValueError("Invalid joint, tool or gripper feedback")
    return arm


async def photo(station, camera):
    if camera.startswith("usb:"):
        from application.usb import snapshot

        return await snapshot(camera)
    shot = await station.camera_jpeg(camera)
    fresh(shot.captured_at_unix_ns, 2.0)
    return shot.jpeg, int(shot.captured_at_unix_ns) / 1e9


async def physical(camera):
    serial, version = calibration()
    if not serial:
        raise ValueError("Physical capture requires this arm's saved RUA setup")
    robot = f"so101-{serial}"
    async with (
        asyncio.timeout(6),
        StationClient(server=HARDWARE, media_server=HARDWARE) as station,
    ):
        before = arm_feedback(await station.state(), robot)
        image, captured = await photo(station, camera)
        after = arm_feedback(await station.state(), robot)
        if (
            max(
                abs(a - b)
                for a, b in zip(before.measured_joints, after.measured_joints)
            )
            > 0.01
            or before.revision != after.revision
        ):
            raise ValueError("Arm moved or was interrupted during capture")
        if abs(int(after.sampled_unix_nano.root) / 1e9 - captured) > 0.5:
            raise ValueError("Camera and arm timestamps differ by more than 0.5 s")
        probe = ActionSequenceRequest.model_validate(
            {
                "steps": [
                    {
                        "arms": {
                            "arm": {
                                "goal": {
                                    "kind": "joints",
                                    "joints": after.measured_joints,
                                }
                            }
                        }
                    }
                ]
            }
        )
        compiled = await compile_sequence(station, probe)
        capture = Capture(
            station_configuration=compiled.targets["arm"].configuration_identity,
            source="station",
            camera=camera,
            robot=robot,
            captured_s=captured,
            joints=after.measured_joints,
            jaw=after.gripper_opening,
            tool_m=after.tool.position,
            config_sha256=digest(calibrated_config().read_bytes()),
            calibration_sha256=version,
        )
    return capture, image
