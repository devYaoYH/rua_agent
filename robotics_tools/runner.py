"""Launch a central harness with the same local tools and timestamp its events."""

import asyncio
import json
import os
import signal
import time

from application.contracts import ROOT
from robotics_tools import tracing


def native_command(harness, prompt):
    executable = str(ROOT / "bin/rua-tools")
    config = {
        "command": executable,
        "args": ["mcp"],
        "env": {"RUA_TRACE_SESSION": tracing.SESSION},
    }
    if harness == "codex":
        return [
            "codex",
            "exec",
            "--json",
            "-C",
            str(ROOT),
            "-c",
            f"mcp_servers.rua_robotics.command={json.dumps(executable)}",
            "-c",
            'mcp_servers.rua_robotics.args=["mcp"]',
            "-c",
            f"mcp_servers.rua_robotics.env.RUA_TRACE_SESSION={json.dumps(tracing.SESSION)}",
            "-c",
            f"mcp_servers.adb_camera.command={json.dumps(str(ROOT / 'bin/adb-capture'))}",
            "-c",
            'mcp_servers.adb_camera.args=["mcp"]',
            prompt,
        ]
    return [
        "claude",
        "-p",
        prompt,
        "--model",
        "claude-haiku-5-5",
        "--output-format",
        "stream-json",
        "--verbose",
        "--include-partial-messages",
        "--mcp-config",
        json.dumps({"mcpServers": {"rua_robotics": config}}),
    ]


async def run(harness, goal):
    loop = asyncio.get_running_loop()
    current = asyncio.current_task()
    loop.add_signal_handler(signal.SIGTERM, current.cancel)
    prompt = (ROOT / "integrations/AGENT.md").read_text() + "\nUser request\n" + goal
    tracing.record("agent_run_started", phase=harness, summary=goal)
    started = time.perf_counter()
    try:
        if harness == "antigravity":
            from google import genai
            from robotics_tools.hosted import run as hosted_run

            key = os.environ.get("GEMINI_API_KEY")
            if not key:
                raise ValueError(
                    "Set GEMINI_API_KEY in the environment or private .env"
                )
            with genai.Client(
                api_key=key, http_options={"api_version": "v1beta"}
            ) as client:
                output = await hosted_run(client, goal)
            print(output or "")
        else:
            await native_run(harness, prompt)
    except BaseException as exc:
        tracing.record(
            "agent_run_failed",
            phase=harness,
            summary=str(exc) or type(exc).__name__,
            duration_s=time.perf_counter() - started,
        )
        raise
    else:
        tracing.record(
            "agent_run_completed",
            phase=harness,
            duration_s=time.perf_counter() - started,
        )
    finally:
        loop.remove_signal_handler(signal.SIGTERM)
        print(json.dumps({"trace": tracing.report()}))


async def native_run(harness, prompt):
    env = {**os.environ, "RUA_TRACE_SESSION": tracing.SESSION}
    process = await asyncio.create_subprocess_exec(
        *native_command(harness, prompt),
        cwd=ROOT,
        env=env,
        stdin=asyncio.subprocess.DEVNULL,
        stdout=asyncio.subprocess.PIPE,
        limit=8_000_000,
    )
    try:
        async for line in process.stdout:
            text = line.decode("utf-8", errors="replace").strip()
            try:
                event = json.loads(text)
            except json.JSONDecodeError:
                event = {"type": "stdout", "text": text}
            tracing.record("provider_event", phase=harness, provider_event=event)
            if event.get("type") == "result" and event.get("result"):
                print(event["result"], flush=True)
            item = event.get("item", {})
            if (
                event.get("type") == "item.completed"
                and item.get("type") == "agent_message"
            ):
                print(item.get("text", ""), flush=True)
        if await process.wait():
            raise RuntimeError(f"{harness} exited with code {process.returncode}")
    except BaseException:
        if process.returncode is None:
            process.send_signal(signal.SIGINT)
            try:
                await asyncio.wait_for(process.wait(), timeout=10)
            except TimeoutError:
                process.kill()
                await process.wait()
        raise
