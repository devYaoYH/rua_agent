"""Append timestamped local trace events and render a standalone review page."""

import fcntl
import html
import json
import os
import re
import time
import uuid
from pathlib import Path
from datetime import datetime, timezone

from application.contracts import ROOT

SESSION = os.environ.get("RUA_TRACE_SESSION") or f"session-{uuid.uuid4().hex[:16]}"


def set_session(name):
    global SESSION
    if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]{0,100}", name):
        raise ValueError("Invalid trace session ID")
    SESSION = name
    return SESSION


def directory():
    set_session(SESSION)
    path = ROOT / "runs/traces" / SESSION
    path.mkdir(parents=True, exist_ok=True)
    return path


def scrub(value):
    if isinstance(value, dict):
        return {
            key: (
                "[omitted]"
                if key.lower()
                in {
                    "api_key",
                    "authorization",
                    "access_token",
                    "refresh_token",
                    "secret",
                    "data",
                    "image",
                    "env",
                }
                else scrub(item)
            )
            for key, item in value.items()
        }
    if isinstance(value, (list, tuple)):
        return [scrub(item) for item in value[:100]]
    if isinstance(value, str):
        return value[:12000] + ("…" if len(value) > 12000 else "")
    return value


def record(event, **details):
    entry = {
        "timestamp": datetime.now(timezone.utc).isoformat(timespec="milliseconds"),
        "unix_s": time.time(),
        "session_id": SESSION,
        "event": event,
        **scrub(details),
    }
    path = directory() / "events.jsonl"
    descriptor = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_APPEND, 0o600)
    with os.fdopen(descriptor, "a") as stream:
        fcntl.flock(stream, fcntl.LOCK_EX)
        stream.write(json.dumps(entry, allow_nan=False) + "\n")
    return entry


def report():
    path = directory()
    events_path = path / "events.jsonl"
    contents = ""
    if events_path.exists():
        with events_path.open() as stream:
            fcntl.flock(stream, fcntl.LOCK_SH)
            contents = stream.read()
    complete_lines = [
        line for line in contents.splitlines(keepends=True) if line.endswith("\n")
    ]
    events = sorted(
        (json.loads(line) for line in complete_lines), key=lambda entry: entry["unix_s"]
    )
    durations = {}
    for entry in events:
        if "duration_s" in entry:
            label = (
                entry.get("tool") or f"{entry.get('phase', 'agent')} / {entry['event']}"
            )
            durations[label] = durations.get(label, 0) + entry["duration_s"]
    elapsed = events[-1]["unix_s"] - events[0]["unix_s"] if events else 0
    summary = {
        "session_id": SESSION,
        "events": len(events),
        "incomplete_tail": bool(contents and not contents.endswith("\n")),
        "elapsed_s": elapsed,
        "duration_by_activity_s": durations,
        "events_path": str(path / "events.jsonl"),
        "review": str(path / "index.html"),
    }
    payload = json.dumps(events, allow_nan=False).replace("<", "\\u003c")
    page = Path(__file__).with_name("trace.html").read_text()
    page = page.replace("TRACE_SESSION", html.escape(SESSION))
    page = page.replace("TRACE_SUMMARY", json.dumps(summary).replace("<", "\\u003c"))
    page = page.replace("TRACE_EVENTS", payload)
    (path / "index.html").write_text(page)
    return summary
