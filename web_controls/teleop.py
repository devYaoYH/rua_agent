"""Held-input 3D Cartesian teleoperation through a locally monitored RUA stream."""

import asyncio
import math
import time
import uuid

from hebbian_rua.client.contract.station_api import (
    QuaternionOrientation,
    StationStreamJointsCommand,
)

from .gemini_bridge import GateError, require_fresh

INPUT_TIMEOUT = 0.35
MAX_GESTURE_SECONDS = 15
MAX_LEAD_METERS = 0.006
SOFT_LEAD_METERS = 0.003
CONTROL_PERIOD = 0.04
ACCELERATION_MM_S2 = 20.0


def direction(value):
    if (
        not isinstance(value, list)
        or len(value) != 3
        or any(
            type(v) not in (int, float) or not math.isfinite(v) or abs(v) > 1
            for v in value
        )
    ):
        raise GateError(
            "Joystick direction needs three finite values between −1 and 1."
        )
    norm = max(1.0, math.sqrt(sum(v * v for v in value)))
    return [v / norm for v in value]


def next_target(previous, vector, speed_mm_s, dt):
    return [
        p + v * speed_mm_s / 1000 * min(0.1, max(0.0, dt))
        for p, v in zip(previous, vector)
    ]


def smooth_velocity(previous, vector, speed_mm_s, dt):
    """Bound joystick velocity changes; input loss still stops immediately."""
    desired = [v * speed_mm_s for v in vector]
    delta = [b - a for a, b in zip(previous, desired)]
    length = math.sqrt(sum(v * v for v in delta))
    fraction = (
        min(1.0, ACCELERATION_MM_S2 * min(CONTROL_PERIOD, max(0.0, dt)) / length)
        if length
        else 1.0
    )
    return [a + fraction * d for a, d in zip(previous, delta)]


def tracking_target(previous, measured, velocity_mm_s, dt):
    """Reduce forward integration as tracking lag grows instead of winding up.

    This never pulls an existing goal back to the measured position or expands
    the hard corridor. Opposite input can still bring the goal back toward it.
    """
    lead = [a - b for a, b in zip(previous, measured)]
    distance = math.sqrt(sum(v * v for v in lead))
    if distance > MAX_LEAD_METERS:
        raise GateError(
            "Tool tracking exceeded the 6 mm lead limit. Inspect actual movement."
        )
    step = [v * min(CONTROL_PERIOD, max(0.0, dt)) / 1000 for v in velocity_mm_s]
    if sum(a * b for a, b in zip(lead, step)) > 0:
        fraction = max(0.0, 1.0 - distance / SOFT_LEAD_METERS)
        step = [v * fraction for v in step]
    return [a + b for a, b in zip(previous, step)]


class CartesianTeleop:
    def __init__(self, controller):
        self.controller = controller
        self.active = None
        self.task = None
        self.canceled = {}
        self.notice = "3D controller idle."

    def invalidate(self):
        if self.active:
            self.active["cancelled"] = True

    def status(self, session):
        value = self.active
        return dict(
            active=bool(value and not value["cancelled"]),
            owner=bool(value and value["session"] == session),
            notice=self.notice,
        )

    def guard(self, value):
        c = self.controller
        if value["cancelled"]:
            raise GateError("Joystick released or stopped.")
        if c.generation != value["generation"]:
            raise GateError("Stop interrupted this joystick gesture.")
        if c.owner != value["session"]:
            raise GateError("Manual control belongs to a different session.")
        if c.lease is None:
            raise GateError("Manual control was released.")
        if c.station.lease_lost.is_set():
            raise GateError("RUA control lease was lost.")
        c.voice.require_manual(value["session"])
        now = time.monotonic()
        if now - value["input_at"] > INPUT_TIMEOUT:
            raise GateError("Joystick input timed out. Release and hold again.")
        if now - value["started"] > MAX_GESTURE_SECONDS:
            raise GateError("15-second gesture limit reached. Release and hold again.")

    async def start(self, payload, session):
        c = self.controller
        gesture = payload.get("gesture_id")
        if not isinstance(gesture, str) or not 16 <= len(gesture) <= 80:
            raise GateError("Invalid joystick gesture.")
        now = time.monotonic()
        self.canceled = {
            key: stamp for key, stamp in self.canceled.items() if now - stamp < 30
        }
        if (session, gesture) in self.canceled:
            raise GateError("This gesture was already released.")
        if self.active or c.busy.locked():
            raise GateError("Wait for the previous motion to stop.")
        c.voice.require_manual(session)
        speed = payload.get("speed_mm_s", 3)
        if (
            type(speed) not in (int, float)
            or not math.isfinite(speed)
            or not 1 <= speed <= 5
        ):
            raise GateError("Live Cartesian speed must be 1–5 mm/s.")
        generation = c.generation
        # Reserve the slot before awaiting telemetry; release can cancel admission.
        value = dict(
            session=session,
            gesture=gesture,
            generation=generation,
            cancelled=False,
            vector=[0.0, 0.0, 0.0],
            input_at=now,
            started=now,
            sequence=-1,
            speed=speed,
            episode=str(uuid.uuid4()),
        )
        self.active = value
        try:
            arm = await c.fresh_arm(payload)
            if not arm.tool or arm.mode.value != "holding":
                raise GateError("Enable and hold the arm before 3D control.")
            if (
                arm.gripper_opening is None
                or not math.isfinite(arm.gripper_opening)
                or not all(
                    math.isfinite(p) for p in [*arm.tool.position, *arm.tool.quaternion]
                )
            ):
                raise GateError("Tool or gripper feedback is incomplete.")
            if (session, gesture) in self.canceled:
                raise GateError("Gesture released during admission.")
            self.guard(value)
            value.update(
                arm=arm, position=list(arm.tool.position), operation=uuid.uuid4()
            )
            self.notice = "3D controller ready · hold a stick to move."
            self.task = asyncio.create_task(self.run(value))
            return dict(
                gesture_id=gesture,
                input_timeout_ms=int(INPUT_TIMEOUT * 1000),
                max_seconds=MAX_GESTURE_SECONDS,
            )
        except BaseException:
            if self.active is value:
                self.active = None
            raise

    def update(self, payload, session):
        value = self.active
        if not value and self.notice.startswith("3D stopped:"):
            raise GateError(self.notice + " Release the joystick before retrying.")
        if (
            not value
            or value["session"] != session
            or value["gesture"] != payload.get("gesture_id")
        ):
            raise GateError("No matching live 3D gesture. Release and hold again.")
        if payload.get("held") is not True:
            raise GateError("3D input requires a held joystick.")
        vector = direction(payload.get("direction"))
        sequence = payload.get("sequence")
        if type(sequence) is not int or sequence < 0:
            raise GateError("Invalid joystick input sequence.")
        if sequence <= value["sequence"]:
            return dict(accepted=False)
        self.guard(value)
        value.update(sequence=sequence, vector=vector, input_at=time.monotonic())
        return dict(accepted=True)

    async def stop(self, gesture, session):
        if not isinstance(gesture, str) or not 16 <= len(gesture) <= 80:
            raise GateError("Invalid joystick gesture.")
        self.canceled[(session, gesture)] = time.monotonic()
        if len(self.canceled) > 256:
            self.canceled = dict(list(self.canceled.items())[-256:])
        value = self.active
        if value and value["session"] == session and value["gesture"] == gesture:
            value["cancelled"] = True
            c = self.controller
            if c.owner == session and not c.station.lease_lost.is_set():
                return await c.halt()
        return dict(stopped=True)

    async def run(self, value):
        c = self.controller
        arm = value["arm"]
        expected_id = None
        submitted = False
        sent = 0
        failure = None
        stop_confirmed = False
        target = list(arm.tool.position)
        start = list(target)
        previous_q = list(arm.measured_joints)
        last = time.monotonic()
        last_progress = last
        progress_origin = list(start)
        next_tick = last + CONTROL_PERIOD
        velocity = [0.0, 0.0, 0.0]
        largest_cycle_ms = 0.0
        largest_input_age_ms = 0.0
        try:
            self.guard(value)
            # Begin at the measured configuration: no movement before held input.
            async with c.power_stop:
                self.guard(value)
                async with asyncio.timeout(0.5):
                    submitted = True
                    answer = await c.lease.send(
                        "arm",
                        StationStreamJointsCommand(
                            joints=list(arm.measured_joints),
                            max_joint_speed=math.radians(3),
                        ),
                        expected_revision=arm.revision,
                        operation_id=value["operation"],
                    )
            if answer.status != "accepted" or not answer.records:
                raise GateError("RUA refused the 3D stream.")
            expected_id = answer.records[0].record.command_id
            c.gemini.memory.record(
                value["episode"],
                task="Held-input 3D Cartesian joystick",
                session=value["session"],
                action_kind="manual:cartesian_stream",
                attempted=True,
                outcome={"status": "streaming"},
                starting_position_m=start,
                gripper_opening=arm.gripper_opening,
            )
            while True:
                await asyncio.sleep(max(0.0, next_tick - time.monotonic()))
                next_tick = time.monotonic() + CONTROL_PERIOD
                self.guard(value)
                async with asyncio.timeout(0.5):
                    current = await c.station.arm("arm").state()
                require_fresh(current)
                self.guard(value)
                if current.revision != arm.revision or not current.tool:
                    raise GateError("Arm revision or pose changed.")
                if current.gripper_opening is None or not all(
                    math.isfinite(p) for p in current.tool.position
                ):
                    raise GateError("Tool or gripper feedback became incomplete.")
                value["observed_position_m"] = list(current.tool.position)
                current_id = (
                    current.active_command.command_id
                    if current.active_command
                    else None
                )
                if current_id != expected_id:
                    if (
                        time.monotonic() - value["started"] < 1
                        and current.mode.value == "holding"
                        and sent == 0
                    ):
                        continue
                    raise GateError("Another command interrupted the 3D stream.")
                if current.mode.value != "moving":
                    raise GateError("3D stream is no longer moving.")
                if (
                    abs((current.gripper_opening or 0) - (arm.gripper_opening or 0))
                    > 0.02
                ):
                    raise GateError("Gripper changed during 3D control.")
                now = time.monotonic()
                dt = now - last
                last = now
                largest_cycle_ms = max(largest_cycle_ms, dt * 1000)
                largest_input_age_ms = max(
                    largest_input_age_ms, (now - value["input_at"]) * 1000
                )
                velocity = smooth_velocity(
                    velocity, value["vector"], value["speed"], dt
                )
                target = tracking_target(target, current.tool.position, velocity, dt)
                value["requested_position_m"] = list(target)
                if math.dist(target, start) > 0.05:
                    raise GateError(
                        "50 mm gesture span reached. Release and hold again."
                    )
                if math.dist(target, current.tool.position) > MAX_LEAD_METERS:
                    raise GateError(
                        "Tool tracking exceeded the 6 mm lead limit. Inspect actual movement."
                    )
                if math.dist(current.tool.position, progress_origin) > 0.0005:
                    last_progress = now
                    progress_origin = list(current.tool.position)
                if (
                    math.dist(target, current.tool.position) > 0.002
                    and now - last_progress > 3
                ):
                    raise GateError(
                        "Held input produced insufficient measured movement. Inspect tracking before retrying."
                    )
                async with asyncio.timeout(0.4):
                    preview = await c.station.arm("arm").preview_pose(
                        target,
                        QuaternionOrientation(quaternion=arm.tool.quaternion),
                        max_joint_speed=math.radians(3),
                        max_joint_acceleration=0.5,
                        max_joint_jerk=1.0,
                    )
                outcome = getattr(preview, "outcome", None)
                if (
                    not outcome
                    or outcome.kind != "projected"
                    or not outcome.within_tolerance
                ):
                    raise GateError(
                        "RUA refused or approximated the Cartesian target. Adjust the arm orientation before retrying."
                    )
                q = outcome.pose.joints
                if (
                    len(q) != 5
                    or not all(math.isfinite(x) for x in q)
                    or max(abs(a - b) for a, b in zip(q, previous_q)) > math.radians(5)
                    or max(abs(a - b) for a, b in zip(q, arm.measured_joints))
                    > math.radians(20)
                ):
                    raise GateError(
                        "IK branch or joint excursion changed unexpectedly."
                    )
                if (
                    math.dist(outcome.pose.position, current.tool.position)
                    > MAX_LEAD_METERS
                ):
                    raise GateError("Projected target left the 6 mm tracking lead.")
                self.guard(value)
                async with c.power_stop:
                    self.guard(value)
                    async with asyncio.timeout(0.5):
                        answer = await c.lease.update_stream_goal(
                            value["operation"],
                            sent + 1,
                            list(q),
                            expected_revision=arm.revision,
                        )
                if answer.status != "accepted":
                    raise GateError("RUA refused a live stream update.")
                previous_q = list(q)
                sent += 1
                self.notice = (
                    "Live X/Y/Z control · held input · wrist orientation locked."
                )
        except BaseException as error:
            failure = c.gemini.safe_error(error)
            self.notice = "3D stopped: " + failure
        finally:
            # A replacement lease is already fenced by RUA; never stop its owner.
            try:
                if (
                    submitted
                    and c.owner == value["session"]
                    and c.generation == value["generation"]
                    and not c.station.lease_lost.is_set()
                ):
                    try:
                        result = await c.halt()
                        stop_confirmed = result.get("outcome") == "completed"
                    except Exception as error:
                        self.notice = "3D stop unconfirmed: " + c.gemini.safe_error(
                            error
                        )
            finally:
                if submitted:
                    c.gemini.memory.record(
                        value["episode"],
                        attempted=True,
                        outcome={
                            "status": "control_loop_ended",
                            "detail": failure or "Input released",
                            "updates": sent,
                            "stop_confirmed_by_loop": stop_confirmed,
                            "max_cycle_ms": round(largest_cycle_ms, 1),
                            "max_input_age_ms": round(largest_input_age_ms, 1),
                        },
                        last_observed_position_m=value.get("observed_position_m"),
                        last_requested_position_m=value.get("requested_position_m"),
                        review={
                            "source": "executor",
                            "verdict": "uncertain",
                            "evidence": "Live control records are not a calibrated trajectory or verified object interaction.",
                        },
                    )
                if self.active is value:
                    self.active = None
