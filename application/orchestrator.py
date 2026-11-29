"""Persistent robotics orchestration engine embedded in the operator console.

This module owns conversation, tool execution and review state. It does not
bind a socket or serve a second web application.
"""

import asyncio
import copy
import html
import json
import os
import re
import threading
import time
from concurrent.futures import ThreadPoolExecutor

from dotenv import load_dotenv

from application.antigravity import MODEL
from application.contracts import ROOT
from application.orchestration_agent import turn, allowed_tools
from robotics_tools import tracing
from robotics_tools.connection import MCPConnection
from robotics_tools.operations import episode_path

CONTROL_TOOLS = {
    "robotics_joint_state",
    "robotics_arm_power",
    "robotics_jog_joint",
    "robotics_wrist_move",
    "robotics_set_gripper",
    "robotics_control_stop",
    "robotics_control_camera",
}

SCENE_TOOLS = {
    "adb_devices",
    "adb_camera_photo",
    "robotics_capture",
    "robotics_reconstruct",
}

MOTION_TOOLS = {
    "robotics_arm_power",
    "robotics_jog_joint",
    "robotics_wrist_move",
    "robotics_set_gripper",
    "robotics_execute",
}


def media_url(episode, name):
    return f"/media/{episode}/{name}"


class Application:
    def __init__(self, session, target="simulation", survey=None):
        if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]{0,100}", session):
            raise ValueError("Invalid orchestration session name")
        load_dotenv(ROOT / ".env")
        self.api_key = os.environ.get("GEMINI_API_KEY")
        if target not in {"simulation", "hardware"}:
            raise ValueError("Unknown application target")
        self.target = target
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
            "target": target,
            "survey": survey,
            "scene_photo_id": None,
            "reconstruction_id": None,
            "escalation": None,
        }
        saved = self.directory / "session.json"
        if saved.exists():
            value = json.loads(saved.read_text())
            if value["state"].get("target", "simulation") != target:
                self.mcp.close()
                raise ValueError(
                    "Use a separate session name when changing simulation/hardware target"
                )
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
                    "model": MODEL,
                }
            )

    async def invoke(self, name, arguments):
        target = getattr(self, "target", "simulation")
        if name not in allowed_tools(target):
            return {
                "ok": False,
                "error": {"message": "Tool unavailable for this session target"},
            }
        if name in CONTROL_TOOLS and arguments.get("target", target) != target:
            return {
                "ok": False,
                "error": {"message": f"This interface controls the {target} station"},
            }
        if name in CONTROL_TOOLS:
            arguments = {**arguments, "target": target}
        if name == "robotics_capture" and arguments.get("source", "fixture") != (
            "physical" if target == "hardware" else "mock"
        ):
            return {
                "ok": False,
                "error": {"message": "Capture source does not match session target"},
            }
        state = getattr(self, "state", {})
        if (state.get("escalation") or {}).get("status") == "operator_required":
            if name in MOTION_TOOLS:
                return {
                    "ok": False,
                    "error": {
                        "message": "Operator recovery required before further motion"
                    },
                    "escalation": state["escalation"],
                }
        if name == "robotics_execute":
            submission = next(
                (
                    s
                    for s in state.get("submissions", [])
                    if s["id"] == arguments.get("episode_id")
                ),
                None,
            )
            if not submission or not submission["inspected"]:
                return {
                    "ok": False,
                    "error": {
                        "message": "Inspect and review this session's submission before execution"
                    },
                }
        return await self.mcp.invoke(name, arguments)

    def control(self, name, arguments):
        if name not in SCENE_TOOLS | {"robotics_inspect", "robotics_preflight"}:
            raise ValueError("Unknown manual control tool")
        if not isinstance(arguments, dict) or (
            name in CONTROL_TOOLS
            and arguments.get("target", self.target) != self.target
        ):
            raise ValueError(f"Manual controls require target={self.target}")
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
                    "target",
                    "survey",
                    "scene_photo_id",
                    "reconstruction_id",
                    "escalation",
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
                if name == "adb_camera_photo":
                    self.state["scene_photo_id"] = result["episode_id"]
                if name == "robotics_reconstruct":
                    self.state.update(
                        reconstruction_id=result["episode_id"],
                        capture_id=result["capture_id"],
                        environment_id=None,
                    )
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
                if name == "robotics_execute":
                    self.state.update(feedback=result, escalation=None)
                    for submission in self.state["submissions"]:
                        if submission["id"] == arguments["episode_id"]:
                            submission.update(
                                outcome="completed",
                                feedback=result,
                                execution_target="hardware",
                            )
            if response.get("escalation"):
                self.state.update(
                    escalation=response["escalation"], feedback=response["escalation"]
                )
                for submission in self.state["submissions"]:
                    if submission["id"] == arguments.get("episode_id"):
                        submission.update(
                            outcome="escalated",
                            feedback=response["escalation"],
                            execution_target="hardware",
                        )
                self.event("escalation", **response["escalation"])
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
                escalation=response.get("escalation"),
            )

    def bootstrap(self):
        tracing.set_session(self.state["session"])
        try:
            if self.target == "hardware":
                self.mcp.wait()
                self.assistant(
                    "Physical SO-101 orchestration is ready. Capture a phone scene photo and calibrated wrist/arm state, delegate 3D reconstruction, then rehearse and review in MuJoCo. Physical execution uses the existing preflight and drift monitor."
                )
                self.update(status="ready", busy=False)
                self.export_review()
                return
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

    def submit(self, text, *, planning_only=False):
        with self.lock:
            if self.state["busy"] or self.manual_busy:
                raise ValueError("The agent is still working on the current request")
            if self.target == "simulation" and not self.state["capture_id"]:
                raise ValueError("The workspace has not loaded")
            if not self.api_key:
                raise ValueError(
                    "Set GEMINI_API_KEY in the environment or private .env"
                )
            self.state["messages"].append(
                {"role": "user", "text": text, "time": time.time()}
            )
            self.update(status="thinking", busy=True)
            self.worker.submit(self.run_turn, text, planning_only)

    def run_turn(self, message, planning_only=False):
        tracing.set_session(self.state["session"])
        try:
            asyncio.run(turn(self, message, planning_only=planning_only))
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
                f"<p>Inspection {'passed' if submission['inspected'] else 'pending'} · {'Physical execution' if submission.get('execution_target') == 'hardware' else 'Simulated replay'} {submission['outcome'] or 'pending'}</p>"
                + detail
                + f'<a href="../{submission["id"]}/review.html">Trajectory review</a></section>'
            )
        page = '<!doctype html><meta charset="utf-8"><title>RUA Lab session</title><style>body{font:16px system-ui;max-width:1100px;margin:40px auto;padding:20px;color:#152c37}video{width:100%}article,section{padding:16px;border-bottom:1px solid #ccc}p{white-space:pre-wrap}</style>'
        (self.directory / "review.html").write_text(
            page
            + f"<h1>RUA Lab · Hosted Antigravity</h1><p>{html.escape(self.target)} session · SO-101 orchestration.</p>"
            + "".join(cards)
            + transcript
            + '<script>document.querySelectorAll("video[data-stop]").forEach(v=>v.addEventListener("timeupdate",()=>{if(v.currentTime>=Number(v.dataset.stop)){v.pause();v.currentTime=Math.max(0,Number(v.dataset.stop)-.01)}}));</script>'
        )

    def close(self):
        self.worker.shutdown(wait=False, cancel_futures=True)
        self.mcp.close()
