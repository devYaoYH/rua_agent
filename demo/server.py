"""Local HTTP application for the hosted Antigravity robotics demo."""

import argparse
import asyncio
import base64
import copy
import html
import json
import mimetypes
import os
import re
import threading
import time
import uuid
from concurrent.futures import ThreadPoolExecutor
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import unquote, urlsplit

from dotenv import load_dotenv

from application.contracts import ROOT
from robotics_tools import tracing
from robotics_tools.operations import episode_path
from demo.agent import turn
from demo.transport import MCPConnection

WEB = Path(__file__).with_name("web")
CONTROL_TOOLS = {
    "robotics_joint_state",
    "robotics_arm_power",
    "robotics_jog_joint",
    "robotics_set_gripper",
    "robotics_control_stop",
    "robotics_control_camera",
}


def media_url(episode, name):
    return f"/media/{episode}/{name}"


class Application:
    def __init__(self, session):
        load_dotenv(ROOT / ".env")
        self.api_key = os.environ.get("GEMINI_API_KEY")
        self.directory = ROOT / "runs" / session
        self.directory.mkdir(parents=True, exist_ok=True)
        self.lock = threading.RLock()
        self.worker = ThreadPoolExecutor(max_workers=1)
        self.mcp = MCPConnection(session)
        self.manual_busy = False
        self.agent_state = {}
        self.state = {
            "session": session,
            "status": "loading",
            "busy": True,
            "provider": "Hosted Antigravity",
            "api_configured": bool(self.api_key),
            "messages": [],
            "events": [],
            "submissions": [],
            "capture_id": None,
            "environment_id": None,
            "selected_submission": None,
            "allowed_episodes": [],
            "revision": 0,
            "feedback": None,
        }
        saved = self.directory / "session.json"
        if saved.exists():
            value = json.loads(saved.read_text())
            self.state.update(value["state"])
            self.agent_state.update(value["agent"])
            self.state.update(busy=False, status="ready")
            self.export_review()
        else:
            self.worker.submit(self.bootstrap)

    def persist(self):
        with self.lock:
            self.state["revision"] += 1
            temporary = self.directory / "session.tmp"
            temporary.write_text(
                json.dumps({"state": self.state, "agent": self.agent_state}, indent=2)
            )
            temporary.replace(self.directory / "session.json")

    def update(self, **fields):
        with self.lock:
            self.state.update(fields)
            self.persist()

    def snapshot(self):
        with self.lock:
            return copy.deepcopy(
                {
                    **self.state,
                    "mcp_connected": self.mcp.connected,
                    "manual_busy": self.manual_busy,
                }
            )

    async def invoke(self, name, arguments):
        if (
            name in CONTROL_TOOLS
            and arguments.get("target", "simulation") != "simulation"
        ):
            return {
                "ok": False,
                "error": {"message": "This interface controls the simulation station"},
            }
        return await self.mcp.invoke(name, arguments)

    def control(self, name, arguments):
        if name not in CONTROL_TOOLS:
            raise ValueError("Unknown manual control tool")
        if (
            not isinstance(arguments, dict)
            or arguments.get("target", "simulation") != "simulation"
        ):
            raise ValueError("Manual controls require target=simulation")
        stop = name == "robotics_control_stop"
        with self.lock:
            if not stop and (self.state["busy"] or self.manual_busy):
                raise ValueError(
                    "Wait for the current movement or agent request to finish"
                )
            if not stop:
                self.manual_busy = True
        try:
            started = time.perf_counter()
            response = asyncio.run(self.invoke(name, arguments))
            self.tool_result(name, arguments, response, time.perf_counter() - started)
            return response
        finally:
            if not stop:
                with self.lock:
                    self.manual_busy = False

    def event(self, kind, **values):
        with self.lock:
            self.state["events"].append({"kind": kind, "time": time.time(), **values})
            self.persist()

    def assistant(self, text):
        with self.lock:
            self.state["messages"].append(
                {"role": "assistant", "text": text, "time": time.time()}
            )
            self.persist()

    def context(self):
        with self.lock:
            return {
                key: self.state[key]
                for key in (
                    "capture_id",
                    "environment_id",
                    "selected_submission",
                    "feedback",
                )
            }

    def register(self, episode):
        if episode and episode not in self.state["allowed_episodes"]:
            episode_path(episode)
            self.state["allowed_episodes"].append(episode)

    def tool_result(self, name, arguments, response, seconds):
        from application.contracts import digest
        from robotics_tools.tracing import scrub

        with self.lock:
            result = response.get("result", {})
            self.register(arguments.get("episode_id"))
            self.register(result.get("episode_id"))
            if response["ok"]:
                if name == "robotics_capture":
                    self.state.update(
                        capture_id=result["episode_id"], environment_id=None
                    )
                if name == "robotics_build_environment":
                    self.state["environment_id"] = result["episode_id"]
                if name in {"robotics_simulate", "robotics_plan_pickup"}:
                    episode = result["episode_id"]
                    directory = episode_path(episode)
                    waypoints = json.loads((directory / "waypoints.json").read_bytes())
                    source = json.loads((directory / "sequence.json").read_bytes())
                    self.state["submissions"].append(
                        {
                            "id": episode,
                            "goal": (directory / "request.txt").read_text(),
                            "video": media_url(episode, "trajectory.mp4"),
                            "review": media_url(episode, "review.html"),
                            "waypoints": waypoints["checkpoints"],
                            "bounds": waypoints["bounds"],
                            "duration_s": waypoints["frames"][-1]["time_s"],
                            "sequence": source,
                            "sha256": digest(
                                (directory / "sequence.json").read_bytes()
                            )[:12],
                            "inspected": False,
                            "outcome": None,
                        }
                    )
                    self.state["selected_submission"] = episode
                if name == "robotics_inspect":
                    for submission in self.state["submissions"]:
                        if submission["id"] == result["episode_id"]:
                            submission["inspected"] = True
                if name == "robotics_mock_execute":
                    self.state["feedback"] = result
                    next_capture = result["next_capture_id"]
                    self.register(next_capture)
                    self.state.update(capture_id=next_capture, environment_id=None)
                    for submission in self.state["submissions"]:
                        if submission["id"] == arguments["episode_id"]:
                            submission["outcome"] = result["outcome"]
                            submission["feedback"] = result
            self.event(
                "tool_completed",
                name=name,
                ok=response["ok"],
                duration_s=round(seconds, 3),
                arguments=arguments,
                result=scrub(result)
                if name
                not in {"robotics_artifact", "robotics_skill", "robotics_capabilities"}
                else None,
                error=response.get("error"),
            )

    def bootstrap(self):
        tracing.set_session(self.state["session"])
        try:
            result = asyncio.run(self.invoke("robotics_capture", {"source": "mock"}))
            self.tool_result("robotics_capture", {"source": "mock"}, result, 0)
            if not result["ok"]:
                raise RuntimeError(result["error"]["message"])
            self.assistant(
                "The mock workspace is ready. Ask me to pick up the scoop, review the staged MuJoCo rehearsal, and run a monitored simulation replay."
            )
            self.update(status="ready", busy=False)
            self.export_review()
        except Exception as exc:
            self.assistant(f"Workspace setup failed. {exc}")
            self.update(status="error", busy=False)

    def submit(self, text):
        with self.lock:
            if self.state["busy"] or self.manual_busy:
                raise ValueError("The agent is still working on the current request")
            if not self.state["capture_id"]:
                raise ValueError("The workspace has not loaded")
            if not self.api_key:
                raise ValueError(
                    "Set GEMINI_API_KEY in the environment or private .env"
                )
            self.state["messages"].append(
                {"role": "user", "text": text, "time": time.time()}
            )
            self.update(status="thinking", busy=True)
            self.worker.submit(self.run_turn, text)

    def run_turn(self, message):
        tracing.set_session(self.state["session"])
        try:
            asyncio.run(turn(self, message))
            self.update(status="ready")
        except Exception as exc:
            self.event("error", message=str(exc))
            self.assistant(f"The request stopped. {exc}")
            self.update(status="error")
        finally:
            self.update(busy=False)
            self.export_review()

    def export_review(self):
        state = self.snapshot()
        transcript = "".join(
            f"<article><b>{html.escape(m['role'].capitalize())}</b><p>{html.escape(m['text'])}</p></article>"
            for m in state["messages"]
        )
        cards = []
        for submission in state["submissions"]:
            stop = submission.get("feedback", {}).get("stop")
            cutoff = ""
            detail = ""
            if stop:
                offset = (
                    submission["waypoints"][stop["move"] - 2]["time_s"]
                    if stop["move"] > 1
                    else 0
                )
                cutoff = f' data-stop="{offset + stop["reference_time_s"]}"'
                detail = f"<p>{html.escape(stop['reason'])}</p>"
            cards.append(
                f"<section><h2>{html.escape(submission['goal'])}</h2>"
                f'<video controls{cutoff} src="../{submission["id"]}/trajectory.mp4"></video>'
                f"<p>Inspection {'passed' if submission['inspected'] else 'pending'} · Simulated replay {submission['outcome'] or 'pending'}</p>"
                + detail
                + f'<a href="../{submission["id"]}/review.html">Trajectory review</a></section>'
            )
        page = '<!doctype html><meta charset="utf-8"><title>RUA Lab session</title><style>body{font:16px system-ui;max-width:1100px;margin:40px auto;padding:20px;color:#152c37}video{width:100%}article,section{padding:16px;border-bottom:1px solid #ccc}p{white-space:pre-wrap}</style>'
        (self.directory / "review.html").write_text(
            page
            + "<h1>RUA Lab · Hosted Antigravity demo</h1><p>Mesh-based mock workspace. Monitored simulated replay.</p>"
            + "".join(cards)
            + transcript
            + '<script>document.querySelectorAll("video[data-stop]").forEach(v=>v.addEventListener("timeupdate",()=>{if(v.currentTime>=Number(v.dataset.stop)){v.pause();v.currentTime=Math.max(0,Number(v.dataset.stop)-.01)}}));</script>'
        )


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *_):
        pass

    def json_response(self, value, status=200):
        data = json.dumps(value).encode()
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def do_POST(self):
        origin = self.headers.get("Origin")
        if origin and urlsplit(origin).netloc != self.headers.get("Host"):
            return self.json_response({"error": "Cross-origin request rejected"}, 403)
        path = urlsplit(self.path).path
        if path not in {"/api/chat", "/api/control"}:
            return self.json_response({"error": "Unknown endpoint"}, 404)
        try:
            length = int(self.headers.get("Content-Length", "0"))
            if not 0 < length <= 32000:
                raise ValueError("Invalid request size")
            value = json.loads(self.rfile.read(length))
            if path == "/api/control":
                if not isinstance(value, dict):
                    raise ValueError("A control request must be an object")
                return self.json_response(
                    self.server.app.control(
                        value.get("tool"), value.get("arguments", {})
                    )
                )
            if not isinstance(value, dict) or not isinstance(value.get("message"), str):
                raise ValueError("The message must be text")
            text = value["message"].strip()
            if not 0 < len(text) <= 8000:
                raise ValueError("Enter a message up to 8000 characters")
            self.server.app.submit(text)
            return self.json_response({"accepted": True}, 202)
        except (ValueError, TypeError) as exc:
            return self.json_response({"error": str(exc)}, 409)

    def do_GET(self):
        path = unquote(urlsplit(self.path).path)
        if path == "/api/control/state":
            return self.json_response(
                asyncio.run(
                    self.server.app.invoke(
                        "robotics_joint_state", {"target": "simulation"}
                    )
                )
            )
        if path in {"/api/control/camera/overview", "/api/control/camera/wrist"}:
            response = asyncio.run(
                self.server.app.invoke(
                    "robotics_control_camera",
                    {"target": "simulation", "camera": path.rsplit("/", 1)[-1]},
                )
            )
            if not response["ok"]:
                return self.json_response(response, 503)
            data = base64.b64decode(response["result"]["image"]["data"])
            self.send_response(200)
            self.send_header("Content-Type", "image/jpeg")
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)
            return
        if path == "/api/state":
            return self.json_response(self.server.app.snapshot())
        if path == "/api/session":
            return self.json_response({"state": self.server.app.snapshot()})
        if path == "/session-review":
            self.send_response(302)
            self.send_header(
                "Location", f"/media/{self.server.app.state['session']}/review.html"
            )
            self.end_headers()
            return
        if path.startswith("/media/"):
            parts = path.split("/")
            state = self.server.app.snapshot()
            if len(parts) != 4 or (
                parts[2] not in state["allowed_episodes"]
                and (parts[2] != state["session"] or parts[3] != "review.html")
            ):
                return self.json_response({"error": "Unknown artifact"}, 404)
            file = episode_path(parts[2]) / parts[3]
            if file.resolve().parent != episode_path(parts[2]) or file.suffix not in {
                ".jpg",
                ".png",
                ".mp4",
                ".gif",
                ".json",
                ".html",
                ".txt",
                ".mjb",
            }:
                return self.json_response({"error": "Invalid artifact"}, 404)
        else:
            file = WEB / ("index.html" if path == "/" else path.removeprefix("/"))
            if file.resolve().parent != WEB.resolve():
                return self.json_response({"error": "Unknown page"}, 404)
        if not file.is_file():
            return self.json_response({"error": "File unavailable"}, 404)
        self.file_response(file)

    def file_response(self, file):
        size = file.stat().st_size
        start, end = 0, size - 1
        byte_range = self.headers.get("Range")
        if byte_range:
            match = re.fullmatch(r"bytes=(\d*)-(\d*)", byte_range)
            if not match or not any(match.groups()):
                self.send_error(416)
                return
            if match[1]:
                start = int(match[1])
                end = min(int(match[2]) if match[2] else size - 1, size - 1)
            else:
                start = max(0, size - int(match[2]))
            if start >= size or end < start:
                self.send_error(416)
                return
        self.send_response(206 if byte_range else 200)
        self.send_header(
            "Content-Type",
            mimetypes.guess_type(file.name)[0] or "application/octet-stream",
        )
        self.send_header("Content-Length", str(end - start + 1))
        self.send_header("Accept-Ranges", "bytes")
        self.send_header("Cache-Control", "no-cache")
        if byte_range:
            self.send_header("Content-Range", f"bytes {start}-{end}/{size}")
        self.end_headers()
        try:
            with file.open("rb") as stream:
                stream.seek(start)
                left = end - start + 1
                while left:
                    block = stream.read(min(left, 128 * 1024))
                    if not block:
                        break
                    self.wfile.write(block)
                    left -= len(block)
        except (BrokenPipeError, ConnectionResetError):
            pass


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8787)
    parser.add_argument("--session", default="demo-" + uuid.uuid4().hex[:10])
    args = parser.parse_args()
    if not re.fullmatch(r"demo-[A-Za-z0-9_-]{1,70}", args.session):
        parser.error(
            "--session must start with demo- and contain letters, numbers, - or _"
        )
    server = ThreadingHTTPServer(("127.0.0.1", args.port), Handler)
    server.app = Application(args.session)
    print(
        f"RUA Lab http://127.0.0.1:{server.server_port} · session {args.session}",
        flush=True,
    )
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        server.app.mcp.close()


if __name__ == "__main__":
    main()
