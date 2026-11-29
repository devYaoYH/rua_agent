"""Local click-to-jog operator panel backed by the installed RUA SDK."""

import argparse
import asyncio
import concurrent.futures
import json
import math
import secrets
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlsplit

from hebbian_rua import StationClient
from hebbian_rua.client.contract.station_api import LeaseHolder, OnInterruption
from .gemini_bridge import GeminiBridge, GateError, DEFAULT_MODEL
from . import waypoint_planner
from .voice import VoiceController, MAX_AUDIO_BYTES, VOICE_MODEL, transcribe
from .teleop import CartesianTeleop

ASSETS = Path(__file__).with_name("arm_panel")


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
                    frame = await self.station.camera_jpeg(self.camera_name)
                self.camera = frame.jpeg
                self.camera_time = time.monotonic()
                self.camera_source_time = frame.captured_at_unix_ns/1e9 if frame.captured_at_unix_ns else None
                self.camera_error = None
            except Exception as error:
                self.camera_error = str(error)
            await asyncio.sleep(0.2)

    async def close(self):
        self.teleop.invalidate()
        tasks=[task for task in (getattr(self,"watch_task",None),getattr(self,"camera_task",None),self.teleop.task) if task and not task.done()]
        for task in tasks:task.cancel()
        if tasks:await asyncio.gather(*tasks,return_exceptions=True)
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
                self.notice = "Stop could not be confirmed. Inspect the arm and station."
                raise PanelError(result.detail or result.outcome.value)
            self.notice = "Stopped. Holding current position."
            if release:
                await self.release()
        return self.last_result

    async def watch(self):
        while True:
            await asyncio.sleep(0.25)
            if self.owner and (time.monotonic() - self.heartbeat > 2 or self.station.lease_lost.is_set()):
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
        async with asyncio.timeout(3):
            state = await self.station.state()
        data = state.model_dump(mode="json")
        return {"station": data, "owner": self.owner is not None and self.owner == session, "controlled": self.owner is not None,
                "busy": self.busy.locked() or bool(self.teleop.active), "notice": self.notice, "result": self.last_result,
                "camera_age": time.monotonic() - self.camera_time if self.camera else None,
                "camera_error": self.camera_error, "gemini": self.gemini.status(session),"teleop":self.teleop.status(session)}

    async def fresh_arm(self, payload):
        state = await self.station.state()
        arm = next((arm for arm in state.arms if arm.arm == "arm"), None)
        if arm is None or not arm.sampled_unix_nano:
            raise PanelError("No arm feedback.")
        age = time.time() - int(arm.sampled_unix_nano.root) / 1e9
        if not -0.1 <= age < 1:
            raise PanelError("Arm feedback is stale. Movement blocked.")
        if payload.get("revision") != arm.revision:
            raise PanelError("Arm state changed. Review the current feedback and retry.")
        if arm.fault or arm.active_trip or arm.interlocks:
            raise PanelError(arm.fault or arm.active_trip or str(arm.interlocks))
        if len(arm.measured_joints) != 5 or not all(map(math.isfinite, arm.measured_joints)):
            raise PanelError("Incomplete joint feedback.")
        return arm

    @staticmethod
    def describe(result):
        return {"outcome": result.outcome.value, "detail": result.detail,
                "limited": result.was_limited, "record": result.record.model_dump(mode="json")}

    async def action(self, payload, session, *, voice_expected=None):
        action = payload.get("action")
        if action == "heartbeat":
            if self.owner == session:
                self.heartbeat = time.monotonic()
            return {"ok": True}
        if action == "learning_feedback":
            try:
                self.gemini.memory.feedback(payload.get("episode_id"), session,
                    payload.get("verdict"), payload.get("note", ""))
            except ValueError as error:
                raise PanelError(str(error)) from None
            return {"ok": True}
        if action in ("stop", "release"):
            if action == "release" and self.owner != session:
                return {"ok": True}
            return await self.halt(release=action == "release")
        if action in ("teleop_start","teleop_update","teleop_stop"):
            try:
                if action=="teleop_start":return await self.teleop.start(payload,session)
                if action=="teleop_update":return self.teleop.update(payload,session)
                return await self.teleop.stop(payload.get("gesture_id"),session)
            except GateError as error:
                if action=="teleop_update":
                    try:await self.teleop.stop(payload.get("gesture_id"),session)
                    except GateError:pass
                raise PanelError(str(error)) from None
        if self.teleop.active and action not in ("voice_review","voice_cancel","learning_feedback"):
            raise PanelError("Release the 3D joysticks before another command.")
        if action in ("voice_review", "voice_confirm", "voice_cancel"):
            try:
                if action == "voice_review":
                    return await self.voice.review(payload, session)
                if action == "voice_cancel":
                    self.voice.cancel(session, payload.get("confirmation_token"))
                    return {"ok": True}
                reviewed = self.voice.consume(payload.get("confirmation_token"), session)
                intent = reviewed["intent"]
                command = {key:value for key,value in intent.items() if key in ("joint", "delta", "speed")}
                command.update(action=intent["kind"], revision=reviewed["arm"].revision)
                return await self.action(command, session, voice_expected=reviewed)
            except GateError as error:
                raise PanelError(str(error)) from None
        if action in ("waypoint_capture", "waypoint_preview"):
            # Planning shares feedback but never takes a lease or commands motors.
            if self.busy.locked():
                raise PanelError("Wait for the current command before capturing or previewing.")
            generation = self.generation
            async with self.busy:
                try:
                    arm = await self.fresh_arm(payload)
                    state = await self.station.state()
                    if payload.get("robot") not in (None, state.robot):
                        raise GateError("This draft belongs to a different robot. Start a new draft for this arm.")
                    if action == "waypoint_capture":
                        result = waypoint_planner.capture(arm, state.robot)
                    else:
                        result = await waypoint_planner.preview(self.station, arm,
                            payload.get("waypoints"), payload.get("speed", 3))
                    if generation != self.generation:
                        raise GateError("Planning canceled by Stop.")
                    return result
                except GateError as error:
                    raise PanelError(str(error)) from None
        if action == "gemini_analyze":
            generation = self.generation
            try:
                return await self.gemini.propose(self.station, payload.get("task", ""), session,
                    payload.get("cameras", ["wrist"]), payload.get("model", DEFAULT_MODEL),
                    valid=lambda: self.generation == generation)
            except GateError as error:
                raise PanelError(str(error)) from None
        if action == "gemini_execute":
            if self.busy.locked():
                raise PanelError("A command is running. Wait, or press Stop.")
            generation = self.generation
            def valid():
                return self.generation == generation and self.owner == session and time.monotonic() - self.heartbeat < 2
            async with self.busy:
                try:
                    result = await self.gemini.execute(self.station, self.lease, payload.get("proposal_id"), session, valid=valid)
                except GateError as error:
                    raise PanelError(str(error)) from None
                self.notice = f"Gemini: {result['outcome']} — {result.get('detail') or ''}"
                return result
        if action not in ("enable", "jog", "gripper", "disable"):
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
                        "Local arm panel", holder=LeaseHolder.manual,
                        on_interruption=OnInterruption.return_lease)
                    lease = await context.__aenter__()
                    if generation != self.generation:
                        await context.__aexit__(None, None, None)
                        raise PanelError("Canceled by Stop.")
                    self.lease_context, self.lease = context, lease
                    self.owner, self.heartbeat = session, time.monotonic()
                async with self.power_stop:
                    if generation != self.generation:
                        raise PanelError("Canceled by Stop.")
                    result = await self.station.arm("arm").enable(expected_revision=arm.revision)
                if not result.completed:
                    await self.release()
            else:
                if self.owner != session or self.lease is None or self.station.lease_lost.is_set():
                    raise PanelError("Enable control before moving.")
                if time.monotonic() - self.heartbeat > 2:
                    raise PanelError("Operator connection expired. Enable again.")
                if action == "disable":
                    if payload.get("supported") is not True:
                        raise PanelError("Support the arm before removing torque.")
                    async with self.power_stop:
                        result = await self.station.arm("arm").disable(expected_revision=arm.revision)
                        if result.completed:
                            await self.release()
                else:
                    if arm.mode.value != "holding":
                        raise PanelError("The arm must be holding before a jog.")
                    speed = math.radians(number(payload, "speed", 1, 10))
                    if action == "jog":
                        index = payload.get("joint")
                        if type(index) is not int or not 0 <= index < 5:
                            raise PanelError("Invalid joint.")
                        delta = number(payload, "delta", -5, 5)
                        target = list(arm.measured_joints)
                        target[index] += math.radians(delta)
                        command = self.lease.arm("arm").move_to_joints(
                            target, max_joint_speed=speed, max_joint_acceleration=0.5,
                            max_joint_jerk=1.0, expected_revision=arm.revision)
                    else:
                        delta = number(payload, "delta", -0.05, 0.05)
                        if arm.gripper_opening is None or not math.isfinite(arm.gripper_opening):
                            raise PanelError("No gripper feedback.")
                        opening = min(1.0, max(0.0, arm.gripper_opening + delta))
                        command = self.lease.arm("arm").set_gripper(
                            opening, max_joint_speed=speed, expected_revision=arm.revision)
                    try:
                        if voice_expected is not None:
                            self.gemini.memory.record(voice_expected["episode"], task=voice_expected["intent"]["label"],
                                session=session, action_kind="manual:reviewed_step", attempted=True,
                                outcome={"status":"submitted_outcome_pending"})
                        async with asyncio.timeout(20):
                            result = await command
                    except BaseException:
                        if voice_expected is not None:
                            self.gemini.memory.record(voice_expected["episode"], outcome={"status":"interrupted","detail":"Manual step interrupted; inspect native feedback."})
                        await self.halt()
                        raise
            self.last_result = self.describe(result)
            if voice_expected is not None:
                self.gemini.memory.record(voice_expected["episode"], outcome=self.last_result,
                    review={"source":"executor", "verdict":"uncertain",
                        "evidence":"Reviewed manual motor result; contact and task success are not established."})
            self.notice = f"{action.capitalize()}: {result.outcome.value}"
            if result.detail:
                self.notice += f" — {result.detail}"
            if result.was_limited:
                self.notice += " — target limited by station"
            return self.last_result


class Handler(BaseHTTPRequestHandler):
    def reply(self, status, data, mime="application/json"):
        self.send_response(status)
        self.send_header("Content-Type", mime)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Content-Security-Policy", "default-src 'self'; style-src 'self'; img-src 'self' blob:; frame-ancestors 'none'")
        self.send_header("Permissions-Policy", "microphone=(self), camera=()")
        self.end_headers()
        self.wfile.write(data)

    def error(self, status, message):
        self.reply(status, json.dumps({"error": message}).encode())

    def allowed(self):
        return any(urlsplit(origin).netloc == self.headers.get("Host") for origin in self.server.allowed_origins)

    def run_async(self, operation):
        future = asyncio.run_coroutine_threadsafe(operation, self.server.loop)
        try:
            return future.result(timeout=50)
        except concurrent.futures.TimeoutError:
            future.cancel()
            raise PanelError("Station request timed out. Check arm status before retrying.")

    def do_GET(self):
        if not self.allowed():
            return self.error(403, "Use the local 127.0.0.1 address.")
        path = self.path.split("?", 1)[0]
        try:
            if path == "/":
                page = (ASSETS / "index.html").read_text().replace("__TOKEN__", self.server.token)
                return self.reply(200, page.encode(), "text/html; charset=utf-8")
            if path in ("/panel.css", "/panel.js", "/waypoints.js", "/waypoints.css", "/touch.js", "/touch.css", "/voice.js"):
                mime = "text/css" if path.endswith("css") else "text/javascript"
                return self.reply(200, (ASSETS / path[1:]).read_bytes(), mime)
            if path == "/api/state":
                data = self.run_async(self.server.controller.state(self.headers.get("X-Session")))
                return self.reply(200, json.dumps(data).encode())
            if path == "/api/camera":
                async def frame():
                    controller = self.server.controller
                    if controller.camera is None or time.monotonic() - controller.camera_time > 2:
                        raise PanelError(controller.camera_error or "Wrist camera is stale.")
                    return controller.camera
                return self.reply(200, self.run_async(frame()), "image/jpeg")
            self.error(404, "Not found.")
        except (BrokenPipeError, ConnectionResetError):
            pass
        except Exception as error:
            self.error(503, str(error))

    def do_POST(self):
        origin = f"http://{self.headers.get('Host')}"
        if not self.allowed() or self.headers.get("Origin") != origin:
            return self.error(403, "Use this local panel to control the arm.")
        if self.headers.get("X-Panel-Token") != self.server.token:
            return self.error(403, "Reload the panel.")
        session = self.headers.get("X-Session", "")
        if not 16 <= len(session) <= 80:
            return self.error(400, "Missing operator session.")
        try:
            length = int(self.headers.get("Content-Length", "0"))
            if self.path == "/api/voice/transcribe":
                if not 0 < length <= MAX_AUDIO_BYTES: raise PanelError("Recording must be nonempty and at most 2 MB.")
                audio = self.rfile.read(length)
                async def recognize():
                    voice = self.server.controller.voice
                    if voice.transcribing.locked(): raise GateError("Another recording is being transcribed. Wait and retry.")
                    async with voice.transcribing:
                        return await transcribe(self.server.controller.gemini, audio,
                            self.headers.get("Content-Type", ""), self.server.voice_model)
                return self.reply(200, json.dumps(self.run_async(recognize())).encode())
            if self.path != "/api/action" or not 0 < length < 16384:
                raise PanelError("Invalid request.")
            payload = json.loads(self.rfile.read(length))
            if not isinstance(payload, dict):
                raise PanelError("Expected an action object.")
            result = self.run_async(self.server.controller.action(payload, session))
            self.reply(200, json.dumps(result).encode())
        except (PanelError, ValueError) as error:
            self.error(409, str(error))
        except (BrokenPipeError, ConnectionResetError):
            pass
        except Exception as error:
            self.error(503, str(error))

    def log_message(self, *_):
        pass


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8796)
    parser.add_argument("--station", default="http://127.0.0.1:8792")
    parser.add_argument("--media-server", help="Optional separate RUA camera companion URL.")
    parser.add_argument("--camera", default="wrist", help="Station camera name for the live feed.")
    parser.add_argument("--host", default="127.0.0.1", help="Use 0.0.0.0 to expose the HTTP panel to Wi-Fi devices.")
    parser.add_argument("--public-url", help="Exact HTTP URL opened on the iPad, e.g. http://192.168.1.20:8796.")
    parser.add_argument("--voice-model", default=VOICE_MODEL, help="Gemini audio model for transcription.")
    args = parser.parse_args()
    origins = {f"http://127.0.0.1:{args.port}"}
    if args.host != "127.0.0.1" and not args.public_url: parser.error("Set --public-url http://LAPTOP_IP:port for Wi-Fi access.")
    if args.public_url:
        try:
            url = urlsplit(args.public_url)
            if (url.scheme != "http" or not url.hostname or url.username or url.password
                    or url.path not in ("", "/") or url.query or url.fragment or url.port != args.port):
                raise ValueError("Use an exact --public-url http://LAPTOP_IP:port matching --port.")
            origins.add(f"http://{url.netloc}")
        except ValueError as error: parser.error(str(error))
    loop = asyncio.new_event_loop()
    controller = Controller(args.station, media_server=args.media_server, camera_name=args.camera)

    def worker():
        asyncio.set_event_loop(loop)
        loop.run_until_complete(controller.start())
        loop.run_forever()

    threading.Thread(target=worker, daemon=True).start()
    server = ThreadingHTTPServer((args.host, args.port), Handler)
    server.daemon_threads = True
    server.loop, server.controller = loop, controller
    server.token = secrets.token_urlsafe(32)
    server.allowed_origins, server.voice_model = origins, args.voice_model
    print(f"Arm control panel: {args.public_url or 'http://127.0.0.1:'+str(args.port)}/", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        if controller.owner:
            try:
                asyncio.run_coroutine_threadsafe(controller.halt(release=True), loop).result(6)
            except Exception as error:
                print(f"Shutdown stop not confirmed: {error}", flush=True)
        server.server_close()
        asyncio.run_coroutine_threadsafe(controller.close(), loop).result(6)
        loop.call_soon_threadsafe(loop.stop)


if __name__ == "__main__":
    main()
