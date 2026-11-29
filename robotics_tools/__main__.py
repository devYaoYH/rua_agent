"""Run `bin/rua-tools list`, `call TOOL --json JSON`, or `mcp`."""

import argparse
import asyncio
import contextlib
import json
import signal
import sys
from pathlib import Path

from dotenv import load_dotenv

from application.contracts import ROOT
from robotics_tools.catalog import call, definitions


async def invoke(name, arguments):
    # Pi and process supervisors use SIGTERM. Cancel through asyncio so a running
    # hardware execution reaches the existing RUA stop-and-confirm handler.
    loop = asyncio.get_running_loop()
    current = asyncio.current_task()
    loop.add_signal_handler(signal.SIGTERM, current.cancel)
    try:
        return await call(name, arguments)
    finally:
        loop.remove_signal_handler(signal.SIGTERM)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("list", help="Print the provider-neutral tool schemas")
    commands.add_parser("mcp", help="Serve MCP over stdin/stdout")
    trace = commands.add_parser("trace", help="Render a local trace session")
    trace.add_argument("session")
    event = commands.add_parser(
        "event", help="Append a harness event to a trace session"
    )
    event.add_argument("session")
    event.add_argument("--json", required=True)
    config = commands.add_parser(
        "config", help="Print MCP configuration for this checkout"
    )
    config.add_argument("harness", choices=["codex", "claude", "antigravity"])
    commands.add_parser(
        "smoke", help="Run a synthetic capture, build, simulation and inspection"
    )
    agent = commands.add_parser("agent", help="Run a traced central harness")
    agent.add_argument(
        "--harness", required=True, choices=["codex", "claude", "antigravity"]
    )
    agent.add_argument("goal")
    command = commands.add_parser(
        "call", help="Call one tool and print a JSON envelope"
    )
    command.add_argument("tool")
    command.add_argument(
        "--trace-session", help="Group calls under this local trace session"
    )
    arguments = command.add_mutually_exclusive_group()
    arguments.add_argument("--json", help="Inline argument object")
    arguments.add_argument(
        "--input", type=Path, help="Read argument JSON from this file"
    )
    args = parser.parse_args()
    load_dotenv(ROOT / ".env")
    from robotics_tools import tracing

    if args.command in {"trace", "event"}:
        tracing.set_session(args.session)
        if args.command == "event":
            entry = json.loads(args.json)
            tracing.record("harness_event", **entry)
            print(json.dumps({"recorded": True}))
        else:
            print(json.dumps(tracing.report()))
        return
    if args.command == "config":
        executable = str(ROOT / "bin/rua-tools")
        if args.harness == "codex":
            print(
                f'[mcp_servers.rua_robotics]\ncommand = {json.dumps(executable)}\nargs = ["mcp"]'
            )
        else:
            print(
                json.dumps(
                    {
                        "mcpServers": {
                            "rua_robotics": {"command": executable, "args": ["mcp"]}
                        }
                    },
                    indent=2,
                )
            )
        return
    if getattr(args, "trace_session", None):
        tracing.set_session(args.trace_session)
    if args.command == "list":
        print(json.dumps(definitions(), indent=2))
        return
    if args.command == "mcp":
        from robotics_tools.mcp import serve

        asyncio.run(serve())
        return
    if args.command == "agent":
        from robotics_tools.runner import run

        asyncio.run(run(args.harness, args.goal))
        return
    if args.command == "smoke":
        from robotics_tools.smoke import run

        with contextlib.redirect_stdout(sys.stderr):
            result = asyncio.run(run())
        print(json.dumps(result))
        return
    try:
        payload = (
            args.json
            if args.json is not None
            else (args.input.read_text() if args.input else sys.stdin.read())
        )
        with contextlib.redirect_stdout(sys.stderr):
            response = asyncio.run(invoke(args.tool, json.loads(payload)))
    except (KeyboardInterrupt, asyncio.CancelledError):
        response = {
            "ok": False,
            "error": {"type": "Cancelled", "message": "Tool call cancelled"},
        }
    except Exception as exc:
        response = {
            "ok": False,
            "error": {"type": type(exc).__name__, "message": str(exc)},
        }
    print(json.dumps(response, allow_nan=False))
    if not response["ok"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
