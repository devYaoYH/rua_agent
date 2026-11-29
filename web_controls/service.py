"""Persistent control service. Owns RUA clients, leases and orchestration state.

The web frontend is a separate process and proxies authenticated requests here.
"""

import argparse
import asyncio
import concurrent.futures
import json
import math
import os
from pathlib import Path
import secrets
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from hebbian_rua import StationClient
from hebbian_rua.client.contract.station_api import LeaseHolder, OnInterruption
from application.contracts import ROOT
from .gemini_bridge import GeminiBridge, GateError, DEFAULT_MODEL
from . import waypoint_planner
from .voice import VoiceController, MAX_AUDIO_BYTES, VOICE_MODEL, transcribe
from .teleop import CartesianTeleop


class PanelError(Exception):
    pass


def number(payload, key, low, high):
    value = payload.get(key)
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise PanelError(f"{key} must be a number.")
    if not math.isfinite(value) or not low <= value <= high:
        raise PanelError(f"{key} must be between {low} and {high}.")
    return value


class Controller:
    def __init__(self, station_url, *, media_server=None, camera_name="wrist"):
        self.station_url = station_url
        self.media_server = media_server
        self.camera_name = camera_name
        self.orchestrator = None
        self.clients = {}
        self.wrist = None
        self.joint_limits = None
        self.owner = None
        self.lease = None
        self.lease_context = None
        self.heartbeat = 0
        self.generation = 0
        self.notice = "Ready. Clear the workspace, then enable the arm."
        self.last_result = None
        self.busy = asyncio.Lock()
        self.power_stop = asyncio.Lock()
        self.camera = None
        self.camera_time = 0
        self.camera_source_time = None
        self.camera_error = "Waiting for wrist camera"
        self.gemini = GeminiBridge()
        self.voice = VoiceController(self)
        self.teleop = CartesianTeleop(self)

    async def start(self):
        self.station = StationClient(self.station_url, media_server=self.media_server)
        self.watch_task = asyncio.create_task(self.watch())
        self.camera_task = asyncio.create_task(self.capture())

    async def capture(self):
        while True:
            try:
                async with asyncio.timeout(3):
                    if self.wrist:
                        jpeg, stamp = await self.wrist.frame(self.station)
                    else:
                        frame = await self.station.camera_jpeg(self.camera_name)
                        jpeg, stamp = (
                            frame.jpeg,
                            frame.captured_at_unix_ns / 1e9
                            if frame.captured_at_unix_ns
                            else None,
                        )
                self.camera = jpeg
                self.camera_time = time.monotonic()
                self.camera_source_time = stamp
                self.camera_error = None
            except Exception as error:
                self.camera_error = str(error)
            await asyncio.sleep(0.2)

    async def close(self):
        self.teleop.invalidate()
        tasks = [
            task
            for task in (
                getattr(self, "watch_task", None),
                getattr(self, "camera_task", None),
                self.teleop.task,
            )
            if task and not task.done()
        ]
        for task in tasks:
            task.cancel()
        if tasks:
            await asyncio.gather(*tasks, return_exceptions=True)
        await self.station.close()

    async def release(self):
        context, self.lease_context = self.lease_context, None
        self.lease = None
        self.owner = None
        if context:
            await context.__aexit__(None, None, None)

    async def halt(self, release=False):
        # Invalidate any action still waiting for feedback or lease acquisition.
        self.generation += 1
        self.voice.cancel()
        self.teleop.invalidate()
        async with self.power_stop:
            result = await self.station.arm("arm").stop()
            self.last_result = self.describe(result)
            if not result.completed:
                self.notice = (
                    "Stop could not be confirmed. Inspect the arm and station."
                )
                raise PanelError(result.detail or result.outcome.value)
            self.notice = "Stopped. Holding current position."
            if release:
                await self.release()
        return self.last_result

    async def watch(self):
        while True:
            await asyncio.sleep(0.25)
            if self.owner and (
                time.monotonic() - self.heartbeat > 2
                or self.station.lease_lost.is_set()
            ):
                try:
                    async with asyncio.timeout(5):
                        await self.halt(release=True)
                    self.notice = "Operator disconnected. Stopped and released control; torque remains on."
                except Exception as error:
                    self.notice = f"Cannot confirm disconnect stop: {error}"
                    # End renewal even if feedback is lost; the station fences expiry.
                    try:
                        await self.release()
                    except Exception:
                        pass

    async def state(self, session):
        now = time.monotonic()
        self.clients = {
            key: stamp for key, stamp in self.clients.items() if now - stamp < 5
        }
        if session and 16 <= len(session) <= 80:
            if len(self.clients) < 64 or session in self.clients:
                self.clients[session] = now
        async with asyncio.timeout(3):
            state = await self.station.state()
        data = state.model_dump(mode="json")
        return {
            "station": data,
            "joint_limits_degrees": [
                [math.degrees(lower), math.degrees(upper)]
                for lower, upper in zip(*self.joint_limits)
            ]
            if self.joint_limits is not None
            else None,
            "connected_clients": len(self.clients),
            "target": self.wrist.target if self.wrist else None,
            "agent_busy": bool(
                self.orchestrator
                and (
                    self.orchestrator.snapshot()["busy"]
                    or self.orchestrator.snapshot()["manual_busy"]
                )
            ),
            "owner": self.owner is not None and self.owner == session,
            "controlled": self.owner is not None,
            "busy": self.busy.locked() or bool(self.teleop.active),
            "notice": self.notice,
            "result": self.last_result,
            "camera_age": time.monotonic() - self.camera_time if self.camera else None,
            "camera_error": self.camera_error,
            "gemini": self.gemini.status(session),
            "teleop": self.teleop.status(session),
        }

    async def fresh_arm(self, payload):
        state = await self.station.state()
        arm = next((arm for arm in state.arms if arm.arm == "arm"), None)
        if arm is None or not arm.sampled_unix_nano:
            raise PanelError("No arm feedback.")
        age = time.time() - int(arm.sampled_unix_nano.root) / 1e9
        if not -0.1 <= age < 1:
            raise PanelError("Arm feedback is stale. Movement blocked.")
        if payload.get("revision") != arm.revision:
            raise PanelError(
                "Arm state changed. Review the current feedback and retry."
            )
        if arm.fault or arm.active_trip or arm.interlocks:
            raise PanelError(arm.fault or arm.active_trip or str(arm.interlocks))
        if len(arm.measured_joints) != 5 or not all(
            map(math.isfinite, arm.measured_joints)
        ):
            raise PanelError("Incomplete joint feedback.")
        return arm

    @staticmethod
    def describe(result):
        return {
            "outcome": result.outcome.value,
            "detail": result.detail,
            "limited": result.was_limited,
            "record": result.record.model_dump(mode="json"),
        }

    async def planner(self, payload=None):
        if not self.orchestrator:
            raise PanelError(
                "Agent unavailable: start the console with --wrist-control hardware or simulation"
            )
        if payload is None:
            return self.orchestrator.snapshot()
        if self.owner or self.teleop.active:
            raise PanelError(
                "Release manual control before handing a task to the agent"
            )
        if payload.get("action") == "agent_tool":
            name = payload.get("tool")
            arguments = payload.get("arguments", {})
            if name not in {
                "adb_devices",
                "adb_camera_photo",
                "robotics_capture",
                "robotics_reconstruct",
                "robotics_inspect",
                "robotics_preflight",
            }:
                raise PanelError(
                    "This tool is not an operator observation/review action"
                )
            if not isinstance(arguments, dict):
                raise PanelError("Tool arguments must be an object")
            return await asyncio.to_thread(self.orchestrator.control, name, arguments)
        message = payload.get("message")
        if not isinstance(message, str) or not 0 < len(message.strip()) <= 8000:
            raise PanelError("Enter a message up to 8000 characters")
        self.orchestrator.submit(message.strip())
        return {"accepted": True}

    async def action(self, payload, session, *, voice_expected=None):
        action = payload.get("action")
        if action in {"agent_submit", "agent_tool"}:
            return await self.planner(payload)
        if action == "heartbeat":
            if self.owner == session:
                self.heartbeat = time.monotonic()
            return {"ok": True}
        if action == "learning_feedback":
            try:
                self.gemini.memory.feedback(
                    payload.get("episode_id"),
                    session,
                    payload.get("verdict"),
                    payload.get("note", ""),
                )
            except ValueError as error:
                raise PanelError(str(error)) from None
            return {"ok": True}
        if action in ("stop", "release"):
            if action == "release" and self.owner != session:
                return {"ok": True}
            return await self.halt(release=action == "release")
        if (
            self.orchestrator
            and self.orchestrator.snapshot()["busy"]
            and action
            in {
                "enable",
                "jog",
                "set_joint",
                "gripper",
                "teleop_start",
                "gemini_execute",
                "voice_confirm",
            }
        ):
            raise PanelError(
                "The agent is working. Stop remains available; wait before taking manual control"
            )
        if action in ("teleop_start", "teleop_update", "teleop_stop"):
            try:
                if action == "teleop_start":
                    return await self.teleop.start(payload, session)
                if action == "teleop_update":
                    return self.teleop.update(payload, session)
                return await self.teleop.stop(payload.get("gesture_id"), session)
            except GateError as error:
                if action == "teleop_update":
                    try:
                        await self.teleop.stop(payload.get("gesture_id"), session)
                    except GateError:
                        pass
                raise PanelError(str(error)) from None
        if self.teleop.active and action not in (
            "voice_review",
            "voice_cancel",
            "learning_feedback",
        ):
            raise PanelError("Release the 3D joysticks before another command.")
        if action in ("voice_review", "voice_confirm", "voice_cancel"):
            try:
                if action == "voice_review":
                    return await self.voice.review(payload, session)
                if action == "voice_cancel":
                    self.voice.cancel(session, payload.get("confirmation_token"))
                    return {"ok": True}
                reviewed = self.voice.consume(
                    payload.get("confirmation_token"), session
                )
                intent = reviewed["intent"]
                command = {
                    key: value
                    for key, value in intent.items()
                    if key in ("joint", "delta", "speed")
                }
                command.update(action=intent["kind"], revision=reviewed["arm"].revision)
                return await self.action(command, session, voice_expected=reviewed)
            except GateError as error:
                raise PanelError(str(error)) from None
        if action in ("waypoint_capture", "waypoint_preview"):
            # Planning shares feedback but never takes a lease or commands motors.
            if self.busy.locked():
                raise PanelError(
                    "Wait for the current command before capturing or previewing."
                )
            generation = self.generation
            async with self.busy:
                try:
                    arm = await self.fresh_arm(payload)
                    state = await self.station.state()
                    if payload.get("robot") not in (None, state.robot):
                        raise GateError(
                            "This draft belongs to a different robot. Start a new draft for this arm."
                        )
                    if action == "waypoint_capture":
                        result = waypoint_planner.capture(arm, state.robot)
                    else:
                        result = await waypoint_planner.preview(
                            self.station,
                            arm,
                            payload.get("waypoints"),
                            payload.get("speed", 3),
                        )
                    if generation != self.generation:
                        raise GateError("Planning canceled by Stop.")
                    return result
                except GateError as error:
                    raise PanelError(str(error)) from None
        if action == "gemini_analyze":
            generation = self.generation
            try:
                return await self.gemini.propose(
                    self.station,
                    payload.get("task", ""),
                    session,
                    payload.get("cameras", ["wrist"]),
                    payload.get("model", DEFAULT_MODEL),
                    valid=lambda: self.generation == generation,
                )
            except GateError as error:
                raise PanelError(str(error)) from None
        if action == "gemini_execute":
            if self.busy.locked():
                raise PanelError("A command is running. Wait, or press Stop.")
            generation = self.generation

            def valid():
                return (
                    self.generation == generation
                    and self.owner == session
                    and time.monotonic() - self.heartbeat < 2
                )

            async with self.busy:
                try:
                    result = await self.gemini.execute(
                        self.station,
                        self.lease,
                        payload.get("proposal_id"),
                        session,
                        valid=valid,
                    )
                except GateError as error:
                    raise PanelError(str(error)) from None
                self.notice = (
                    f"Gemini: {result['outcome']} — {result.get('detail') or ''}"
                )
                return result
        if action not in ("enable", "jog", "set_joint", "gripper", "disable"):
            raise PanelError("Unknown action.")
        if self.busy.locked():
            raise PanelError("A command is running. Wait, or press Stop.")
        generation = self.generation
        async with self.busy:
            if self.owner and self.owner != session:
                raise PanelError("Another panel has control.")
            arm = await self.fresh_arm(payload)
            if generation != self.generation:
                raise PanelError("Canceled by Stop.")
            if voice_expected is not None:
                self.voice.validate(voice_expected, session, arm)
            else:
                self.voice.cancel(session)
            if action == "enable":
                if self.lease is None:
                    context = self.station.holding_lease(
                        "Local arm panel",
                        holder=LeaseHolder.manual,
                        on_interruption=OnInterruption.return_lease,
                    )
                    lease = await context.__aenter__()
                    if generation != self.generation:
                        await context.__aexit__(None, None, None)
                        raise PanelError("Canceled by Stop.")
                    self.lease_context, self.lease = context, lease
                    self.owner, self.heartbeat = session, time.monotonic()
                async with self.power_stop:
                    if generation != self.generation:
                        raise PanelError("Canceled by Stop.")
                    result = await self.station.arm("arm").enable(
                        expected_revision=arm.revision
                    )
                if not result.completed:
                    await self.release()
            else:
                if action != "disable" and (
                    self.owner != session
                    or self.lease is None
                    or self.station.lease_lost.is_set()
                ):
                    raise PanelError("Enable control before moving.")
                if action != "disable" and time.monotonic() - self.heartbeat > 2:
                    raise PanelError("Operator connection expired. Enable again.")
                if action == "disable":
                    if payload.get("supported") is not True:
                        raise PanelError("Support the arm before removing torque.")
                    if arm.mode.value == "moving":
                        raise PanelError("Stop motion before turning the servos off")
                    async with self.power_stop:
                        result = await self.station.arm("arm").disable(
                            expected_revision=arm.revision
                        )
                        if result.completed:
                            await self.release()
                else:
                    if arm.mode.value != "holding":
                        raise PanelError("The arm must be holding before a jog.")
                    speed = math.radians(number(payload, "speed", 1, 10))
                    motion_timeout = 20
                    if action in {"jog", "set_joint"}:
                        index = payload.get("joint")
                        if type(index) is not int or not 0 <= index < 5:
                            raise PanelError("Invalid joint.")
                        target = list(arm.measured_joints)
                        if action == "set_joint":
                            if self.joint_limits is None:
                                raise PanelError(
                                    "Calibrated joint limits are unavailable"
                                )
                            lower, upper = (
                                bounds[index] for bounds in self.joint_limits
                            )
                            angle = math.radians(
                                number(payload, "angle_degrees", -360, 360)
                            )
                            if not lower <= angle <= upper:
                                raise PanelError(
                                    "Joint target exceeds its calibrated limits"
                                )
                            target[index] = angle
                            motion_timeout = min(
                                210,
                                10
                                + 2 * abs(angle - arm.measured_joints[index]) / speed,
                            )
                        else:
                            delta = number(payload, "delta", -5, 5)
                            target[index] += math.radians(delta)
                        command = self.lease.arm("arm").move_to_joints(
                            target,
                            max_joint_speed=speed,
                            max_joint_acceleration=0.5,
                            max_joint_jerk=1.0,
                            expected_revision=arm.revision,
                        )
                    else:
                        delta = number(payload, "delta", -0.05, 0.05)
                        if arm.gripper_opening is None or not math.isfinite(
                            arm.gripper_opening
                        ):
                            raise PanelError("No gripper feedback.")
                        opening = min(1.0, max(0.0, arm.gripper_opening + delta))
                        command = self.lease.arm("arm").set_gripper(
                            opening,
                            max_joint_speed=speed,
                            expected_revision=arm.revision,
                        )
                    try:
                        if voice_expected is not None:
                            self.gemini.memory.record(
                                voice_expected["episode"],
                                task=voice_expected["intent"]["label"],
                                session=session,
                                action_kind="manual:reviewed_step",
                                attempted=True,
                                outcome={"status": "submitted_outcome_pending"},
                            )
                        async with asyncio.timeout(motion_timeout):
                            result = await command
                    except BaseException:
                        if voice_expected is not None:
                            self.gemini.memory.record(
                                voice_expected["episode"],
                                outcome={
                                    "status": "interrupted",
                                    "detail": "Manual step interrupted; inspect native feedback.",
                                },
                            )
                        await self.halt()
                        raise
            self.last_result = self.describe(result)
            if voice_expected is not None:
                self.gemini.memory.record(
                    voice_expected["episode"],
                    outcome=self.last_result,
                    review={
                        "source": "executor",
                        "verdict": "uncertain",
                        "evidence": "Reviewed manual motor result; contact and task success are not established.",
                    },
                )
            self.notice = f"{action.capitalize()}: {result.outcome.value}"
            if result.detail:
                self.notice += f" — {result.detail}"
            if result.was_limited:
                self.notice += " — target limited by station"
            return self.last_result


class ServiceHandler(BaseHTTPRequestHandler):
    def respond(self, status, value, mime="application/json", **headers):
        data = json.dumps(value).encode() if mime == "application/json" else value
        self.send_response(status)
        self.send_header("Content-Type", mime)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        for key, item in headers.items():
            self.send_header(key.replace("_", "-"), item)
        self.end_headers()
        self.wfile.write(data)

    def authorized(self):
        return secrets.compare_digest(
            self.headers.get("X-Operator-Service-Token", ""), self.server.token
        )

    def run_async(self, operation):
        future = asyncio.run_coroutine_threadsafe(operation, self.server.loop)
        try:
            return future.result(timeout=240)
        except concurrent.futures.TimeoutError:
            future.cancel()
            raise PanelError("Request timed out; check backend state before retrying")

    def do_GET(self):
        if not self.authorized():
            return self.respond(403, {"error": "Service authentication required"})
        path = self.path.split("?", 1)[0]
        controller = self.server.controller
        try:
            if path == "/health":
                return self.respond(
                    200,
                    {
                        "target": self.server.target,
                        "station": controller.station_url,
                        "pid": os.getpid(),
                    },
                )
            if path == "/api/state":
                return self.respond(
                    200, self.run_async(controller.state(self.headers.get("X-Session")))
                )
            if path == "/api/orchestration":
                return self.respond(200, self.run_async(controller.planner()))
            if path == "/api/camera":

                async def frame():
                    if (
                        controller.camera is None
                        or time.monotonic() - controller.camera_time > 2
                    ):
                        raise PanelError(
                            controller.camera_error or "Wrist camera unavailable"
                        )
                    return controller.camera, str(
                        round(controller.camera_source_time * 1e9)
                    ) if controller.camera_source_time else ""

                image, key = self.run_async(frame())
                return self.respond(200, image, "image/jpeg", X_Frame_Id=key)
            if path.startswith("/media/") and controller.orchestrator:
                from .artifacts import serve_artifact

                return serve_artifact(self, controller.orchestrator)
            return self.respond(404, {"error": "Unknown service endpoint"})
        except (BrokenPipeError, ConnectionResetError):
            pass
        except Exception as exc:
            self.respond(503, {"error": str(exc)})

    def do_POST(self):
        if not self.authorized():
            return self.respond(403, {"error": "Service authentication required"})
        try:
            size = int(self.headers.get("Content-Length", "0"))
            if self.path == "/api/voice/transcribe":
                if not 0 < size <= MAX_AUDIO_BYTES:
                    raise PanelError("Recording must be nonempty and at most 2 MB")
                audio = self.rfile.read(size)

                async def recognize():
                    voice = self.server.controller.voice
                    if voice.transcribing.locked():
                        raise GateError("Another recording is being transcribed")
                    async with voice.transcribing:
                        return await transcribe(
                            self.server.controller.gemini,
                            audio,
                            self.headers.get("Content-Type", ""),
                            self.server.voice_model,
                        )

                return self.respond(200, self.run_async(recognize()))
            if self.path != "/api/action" or not 0 < size <= 65536:
                raise PanelError("Invalid service request")
            session = self.headers.get("X-Session", "")
            if not 16 <= len(session) <= 80:
                raise PanelError("Missing operator session")
            payload = json.loads(self.rfile.read(size))
            if not isinstance(payload, dict):
                raise PanelError("Expected an action object")
            result = self.run_async(self.server.controller.action(payload, session))
            self.respond(200, result)
        except (PanelError, ValueError) as exc:
            self.respond(409, {"error": str(exc)})
        except (BrokenPipeError, ConnectionResetError):
            pass
        except Exception as exc:
            self.respond(503, {"error": str(exc)})

    def log_message(self, *_):
        pass


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8793)
    parser.add_argument(
        "--target", choices=["hardware", "simulation"], default="hardware"
    )
    parser.add_argument("--station")
    parser.add_argument("--media-server")
    parser.add_argument("--camera", default="wrist")
    parser.add_argument("--session")
    parser.add_argument("--survey", type=Path)
    parser.add_argument("--descriptor", type=Path)
    parser.add_argument("--voice-model", default=VOICE_MODEL)
    args = parser.parse_args()
    from application.orchestrator import Application
    from application.contracts import Survey
    from .wrist_stream import WristGeometry

    geometry = WristGeometry(args.target)
    station = args.station or geometry.url
    if station != geometry.url:
        parser.error(f"Target {args.target} requires station {geometry.url}")
    controller = Controller(
        station, media_server=args.media_server, camera_name=args.camera
    )
    controller.wrist = geometry
    controller.joint_limits = geometry.limits.tolist()
    controller.camera_name = geometry.camera
    survey = (
        Survey.model_validate_json(args.survey.read_bytes()).model_dump(mode="json")
        if args.survey
        else None
    )
    session = args.session or (
        "demo-orchestration-live"
        if args.target == "hardware"
        else "operator-simulation"
    )
    controller.orchestrator = Application(session, target=args.target, survey=survey)
    loop = asyncio.new_event_loop()
    ready = threading.Event()

    def worker():
        asyncio.set_event_loop(loop)
        loop.run_until_complete(controller.start())
        ready.set()
        loop.run_forever()

    threading.Thread(target=worker, daemon=True).start()
    if not ready.wait(10):
        raise RuntimeError("Control service did not initialize")
    server = ThreadingHTTPServer(("127.0.0.1", args.port), ServiceHandler)
    server.daemon_threads = True
    server.loop, server.controller, server.target = loop, controller, args.target
    server.voice_model = args.voice_model
    server.token = secrets.token_urlsafe(32)
    descriptor = (
        args.descriptor or ROOT / "runs" / f"operator-service-{args.target}.json"
    )
    descriptor.parent.mkdir(parents=True, exist_ok=True)
    temporary = descriptor.with_suffix(".tmp")
    descriptor_data = {
        "url": f"http://127.0.0.1:{server.server_port}",
        "token": server.token,
        "target": args.target,
        "pid": os.getpid(),
        "session": session,
    }
    with open(
        temporary, "w", opener=lambda path, flags: os.open(path, flags, 0o600)
    ) as stream:
        json.dump(descriptor_data, stream)
    temporary.chmod(0o600)
    temporary.replace(descriptor)
    print(
        f"Operator control service: 127.0.0.1:{server.server_port} ({args.target})",
        flush=True,
    )
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        if controller.owner:
            try:
                asyncio.run_coroutine_threadsafe(
                    controller.halt(release=True), loop
                ).result(6)
            except Exception as exc:
                print(f"Shutdown stop unconfirmed: {exc}", flush=True)
        server.server_close()
        controller.orchestrator.close()
        asyncio.run_coroutine_threadsafe(controller.close(), loop).result(6)
        loop.call_soon_threadsafe(loop.stop)
        if (
            descriptor.is_file()
            and json.loads(descriptor.read_text()).get("pid") == os.getpid()
        ):
            descriptor.unlink()


if __name__ == "__main__":
    main()
