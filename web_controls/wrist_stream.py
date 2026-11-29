"""Bounded wrist-view jogs against one explicitly selected RUA station."""

import asyncio
import math
import time
from uuid import UUID, uuid4
from hebbian_rua import StationClient
from types import SimpleNamespace

import mujoco
import cv2

import numpy as np
from hebbian_rua.client.contract.station_api import (
    ActionSequenceRequest,
    CommandAccepted,
    StationStreamJointsCommand,
    OnInterruption,
    ProjectedPoseOutcome,
    PreviewRefused,
    QuaternionOrientation,
)

from application.capture import arm_feedback, photo
from application.contracts import calibrated_config, JOINTS
from application.geometry import wrist_pose
from control.sequence import compile_sequence
from robotics_tools import calibration, joints
from simulation.agent_rollout import ArmConfig, build_scene, MujocoSettings

STEP_M = 0.005
MAX_JOG_RAD = math.radians(15)
ROLL_DEG = 3
SPEED = 0.20
DIRECTIONS = {
    "up": (0, -1, 0),
    "down": (0, 1, 0),
    "left": (-1, 0, 0),
    "right": (1, 0, 0),
}
ACTIONS = {*DIRECTIONS, "raise", "lower", "cw", "ccw"}


class JointExcursion(ValueError):
    """The projected joints are calibrated but too far from the measured pose."""


class WristGeometry:
    def __init__(self, target):
        self.target = target
        self.url = joints.endpoint(target)
        config = ArmConfig.model_validate_json(calibrated_config().read_bytes())
        model, data = build_scene({"arm": config}, MujocoSettings())
        self.model, self.data = model, data
        self.robot = joints.robot_name(target)
        self.last_preview = None
        self.axes = [model.joint("arm_" + name).id for name in JOINTS]
        tool = data.site("arm_gripper_frame").xmat.reshape(3, 3)
        axis = tool.T @ data.xaxis[model.joint("arm_wrist_roll").id]
        self.profile = calibration.load() if target == "hardware" else None
        if self.profile:
            self.camera = self.profile["camera"]
            transform = np.asarray(self.profile["T_ee_cam"])
            mount, offset = transform[:3, :3], transform[:3, 3]
        else:
            self.camera = "sim_wrist"
            offset = tool.T @ (data.camera("arm_wrist").xpos - data.site("arm_gripper_frame").xpos)
            mount = (
                tool.T
                @ data.camera("arm_wrist").xmat.reshape(3, 3)
                @ np.diag([1, -1, -1])
            )
        self.optics = SimpleNamespace(
            camera_in_tool_m=offset,
            camera_to_tool_rotvec=cv2.Rodrigues(mount)[0].flatten(),
        )
        self.clockwise = int(np.sign(axis @ mount[:, 2]))
        self.limits = np.array([config.lower_limits, config.upper_limits])

    async def frame(self, station):
        async with asyncio.timeout(6):
            jpeg, stamp = await photo(station, self.camera)
        if self.profile:
            calibration.check_image(self.profile, jpeg)
        return jpeg, stamp

    async def check_station(self, station, arm):
        if self.profile:
            probe = ActionSequenceRequest.model_validate(
                {
                    "steps": [
                        {
                            "arms": {
                                "arm": {
                                    "goal": {
                                        "kind": "joints",
                                        "joints": arm.measured_joints,
                                    }
                                }
                            }
                        }
                    ]
                }
            )
            artifact = await compile_sequence(station, probe)
            if (
                artifact.targets["arm"].configuration_identity
                != self.profile["robot_identity"]["station_configuration"]
            ):
                raise ValueError(
                    "Station configuration differs from the wrist calibration"
                )

    def pose(self, q):
        if np.shape(q) != (len(JOINTS),) or not np.isfinite(q).all():
            raise ValueError("Invalid joint feedback")
        self.data.qpos[self.model.jnt_qposadr[self.axes]] = q
        mujoco.mj_kinematics(self.model, self.data)
        site = self.data.site("arm_gripper_frame")
        center = site.xpos + site.xmat.reshape(3, 3) @ self.optics.camera_in_tool_m
        forward = site.xmat.reshape(3, 3) @ cv2.Rodrigues(self.optics.camera_to_tool_rotvec)[0][:, 2]
        return {"links": [*self.data.xanchor[self.axes].tolist(), site.xpos.tolist()],
                "camera": center.tolist(), "sight": (center + 0.035 * forward).tolist()}

    def twin(self, state):
        try:
            arm = arm_feedback(state, self.robot)
        except ValueError as error:
            return {"error": str(error)}
        q = np.asarray(arm.measured_joints)
        margin = np.minimum(q - self.limits[0], self.limits[1] - q)
        index = int(margin.argmin())
        return {"pose": self.pose(q), "station_tool": arm.tool.position,
                "nearest": {"joint": JOINTS[index], "angle": math.degrees(q[index]),
                            "range": np.degrees(self.limits[:, index]).tolist(),
                            "margin": math.degrees(margin[index])}}

    def check_goal(self, q, measured):
        if q.shape != (len(JOINTS),) or not np.isfinite(q).all():
            raise ValueError("Station returned invalid joint targets")
        for name, target, low, high in zip(JOINTS, q, *self.limits, strict=True):
            if not low <= target <= high:
                raise ValueError(f"{name} target {math.degrees(target):.2f}° outside calibrated "
                                 f"range {math.degrees(low):.2f}° to {math.degrees(high):.2f}°")
        delta = q - measured
        index = int(np.argmax(np.abs(delta)))
        if abs(delta[index]) > MAX_JOG_RAD:
            raise JointExcursion(f"{JOINTS[index]} would change {math.degrees(delta[index]):+.1f}° "
                                 f"in one jog (limit {math.degrees(MAX_JOG_RAD):g}°)")

    def local_orientation(self, projected, measured):
        # Get a tool attitude for the next station IK query. Only the station's
        # separately checked answer can reach the command stream.
        hint = measured + np.clip(projected - measured, -MAX_JOG_RAD, MAX_JOG_RAD)
        for name in ("shoulder_pan", "wrist_roll"):
            i = JOINTS.index(name)
            hint[i] = measured[i]
        self.pose(hint)
        quat = np.empty(4)
        mujoco.mju_mat2Quat(quat, self.data.site("arm_gripper_frame").xmat)
        return QuaternionOrientation(quaternion=np.roll(quat, -1).tolist())

    async def goal(self, station, arm, action):
        if action not in ACTIONS:
            raise ValueError("Unknown wrist direction")
        measured = np.asarray(arm.measured_joints, dtype=float)
        report = {"direction": action, "at": time.time(), "attempts": [], "status": "Previewing"}
        self.last_preview = report
        try:
            if action in {"cw", "ccw"}:
                q = measured.copy()
                q[JOINTS.index("wrist_roll")] += (
                    math.radians(ROLL_DEG) * self.clockwise * (1 if action == "cw" else -1)
                )
                self.check_goal(q, measured)
                report.update(status="Roll within bounds", projected=self.pose(q))
                return q.tolist()
            if action in DIRECTIONS:
                _, rotation = wrist_pose(arm.tool.position, arm.tool.quaternion, self.optics)
                delta = rotation @ DIRECTIONS[action]
            else:
                delta = np.array([0, 0, 1 if action == "raise" else -1])
            orientation = None
            jump_reason = None
            for step in (STEP_M, 0.002, 0.001, 0.00075):
                position = (arm.tool.position + step * delta).tolist()
                attempt = {"step_mm": step * 1000, "requested": position}
                report["attempts"].append(attempt)
                preview = await station.arm("arm").preview_pose(position, orientation, max_joint_speed=SPEED)
                if isinstance(preview, PreviewRefused):
                    raise ValueError(preview.detail or str(preview.reason))
                outcome = preview.outcome
                if not isinstance(outcome, ProjectedPoseOutcome):
                    raise ValueError(outcome.reason)
                q = np.asarray(outcome.pose.joints)
                error = outcome.pose.position_error_meters
                if not np.isfinite([error, *outcome.pose.position]).all():
                    raise ValueError("Invalid station projection")
                report["projected"] = self.pose(q)
                attempt.update(error_mm=error * 1000, projected=outcome.pose.position,
                               reason=outcome.reason)
                if not outcome.within_tolerance and not (outcome.reason or "").startswith("Not reachable exactly:"):
                    raise ValueError(outcome.reason or "Station refused the jog path")
                try:
                    self.check_goal(q, measured)
                except JointExcursion as exc:
                    jump_reason = str(exc)
                    attempt["joint_reason"] = jump_reason
                else:
                    if outcome.within_tolerance and error <= step / 4:
                        report["status"] = "Within tolerance" if step == STEP_M else "Shorter step within tolerance"
                        return q.tolist()
                if step == 0.002:
                    if not jump_reason:
                        break
                    orientation = self.local_orientation(q, measured)
            details = [r for r in (jump_reason, attempt["reason"]) if r]
            details.append(f"{attempt['step_mm']:g} mm request missed by {error * 1000:.2f} mm")
            raise ValueError(". ".join(details))
        except Exception as exc:
            report["status"] = str(exc) or type(exc).__name__
            raise


RENEW_TIMEOUT = 0.55


class HeldDirection:
    """One pointer gesture owns one ordered, cancellable RUA stream operation."""

    def __init__(self, payload, session, lease):
        self.id = UUID(payload["gesture"])
        self.direction = payload["direction"]
        if self.direction not in ACTIONS:
            raise ValueError("Unknown wrist direction")
        self.session = session
        self.lease = lease
        self.revision = payload["revision"]
        self.renewed = time.monotonic()
        self.task = None

    def valid(self, panel):
        return (
            panel.held is self
            and panel.owner == self.session
            and panel.lease is self.lease
            and not panel.station.lease_lost.is_set()
            and time.monotonic() - self.renewed < RENEW_TIMEOUT
            and time.monotonic() - panel.camera_time < 1
            and not panel.camera_error
        )

    async def run(self, panel):
        try:
            await stream_direction(
                panel.station,
                self.lease,
                panel.wrist,
                self.direction,
                self.revision,
                self.id,
                lambda: self.valid(panel),
            )
            reason = "Hold signal, camera or lease expired"
        except Exception as exc:
            reason = str(exc) or type(exc).__name__
        if panel.held is self:
            try:
                await panel.halt()
                panel.notice = f"{reason}. Motion stopped."
            except Exception as exc:
                panel.notice = f"Stop unconfirmed: {exc}"


async def stream_direction(
    station, lease, geometry, direction, revision, operation_id, valid
):
    """Feed a single native RUA trajectory smoother with bounded local IK goals."""
    sequence = 0
    while valid():
        async with asyncio.timeout(1):
            arm = await joints.feedback(station, geometry.target)
            if arm.revision != revision or arm.mode not in (
                ("holding",) if sequence == 0 else ("moving", "holding")
            ):
                raise ValueError("Arm mode or revision changed")
            if sequence == 0:
                await geometry.check_station(station, arm)
            q = await geometry.goal(station, arm, direction)
            if not valid():
                break
            if sequence == 0:
                command = StationStreamJointsCommand(joints=q, max_joint_speed=SPEED)
                answer = await lease.send(
                    "arm",
                    command,
                    expected_revision=revision,
                    operation_id=operation_id,
                )
            else:
                answer = await lease.update_stream_goal(
                    operation_id, sequence, q, expected_revision=revision
                )
            if not isinstance(answer, CommandAccepted):
                raise ValueError(answer.detail or str(answer.reason))
            sequence += 1
        await asyncio.sleep(0.08)
    return sequence


async def timed_move(params):
    """Agent entry point. A deadline replaces the browser's pointer heartbeat."""
    geometry = WristGeometry(params.target)
    async with StationClient(server=geometry.url, media_server=geometry.url) as station:
        async with station.holding_lease(
            "Timed wrist control", on_interruption=OnInterruption.return_lease
        ) as lease:
            before = await joints.feedback(station, params.target)
            if before.mode != "holding" or before.revision != params.expected_revision:
                raise ValueError("Expected the enabled arm at the supplied revision")
            _, stamp = await geometry.frame(station)
            if not -0.1 <= time.time() - stamp < 1:
                raise ValueError("Wrist image expired")
            deadline = time.monotonic() + params.duration_s
            op = uuid4()

            async def camera_watch():
                nonlocal stamp
                while True:
                    await asyncio.sleep(0.15)
                    _, next_stamp = await geometry.frame(station)
                    if next_stamp <= stamp or not -0.1 <= time.time() - next_stamp < 1:
                        raise ValueError("Wrist image expired")
                    stamp = next_stamp

            watcher = asyncio.create_task(camera_watch())

            def valid():
                return (
                    time.monotonic() < deadline
                    and time.time() - stamp < 1
                    and not station.lease_lost.is_set()
                    and not watcher.done()
                )

            try:
                # Hard cutoff also bounds a stalled IK or update RPC.
                task = asyncio.create_task(
                    stream_direction(
                        station,
                        lease,
                        geometry,
                        params.direction,
                        before.revision,
                        op,
                        valid,
                    )
                )
                done, _ = await asyncio.wait(
                    [task, watcher],
                    timeout=max(0, deadline - time.monotonic()),
                    return_when=asyncio.FIRST_COMPLETED,
                )
                if watcher in done:
                    watcher.result()
                if task in done:
                    task.result()
                if time.time() - stamp >= 1 or station.lease_lost.is_set():
                    raise ValueError("Camera or lease lost")
            finally:
                task.cancel()
                watcher.cancel()
                try:
                    async with asyncio.timeout(2):
                        await lease.cancel_operation(op)
                finally:
                    if not station.lease_lost.is_set():
                        await joints.stop(station)
                    await asyncio.gather(task, watcher, return_exceptions=True)
            record = (await station.get_operation(op)).root
            if record.state != "finished" or not record.records:
                raise ValueError(f"Stream did not complete admission: {record.state}")
            async with asyncio.timeout(2):
                await station.wait_for_state(
                    lambda state: any(
                        a.arm == "arm" and a.mode == "holding" for a in state.arms
                    )
                )
            after = await joints.feedback(station, params.target)
            return {
                "target": params.target,
                "direction": params.direction,
                "operation_id": str(op),
                "stopped": True,
                "before": joints.describe(before, params.target),
                "after": joints.describe(after, params.target),
                "records": [r.model_dump(mode="json") for r in record.records],
            }
