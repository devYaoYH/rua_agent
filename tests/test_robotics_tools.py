"""Regression checks for the provider-independent tool and transport contracts."""

import asyncio
import json
import subprocess
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from mcp import ClientSession, StdioServerParameters
from mcp.client.stdio import stdio_client

from application.contracts import ROOT
from robotics_tools.catalog import call, definitions
from robotics_tools.hosted import function_tools, run
from robotics_tools import tracing
from robotics_tools.runner import native_command
from robotics_tools.operations import episode_path, seal, verified_files


class CatalogTests(unittest.IsolatedAsyncioTestCase):
    async def test_schema_rejects_paths_extra_fields_and_unknown_tools(self):
        for name, arguments in [
            ("robotics_inspect", {"episode_id": "../private"}),
            (
                "robotics_inspect",
                {"episode_id": "agent-valid", "server": "http://other"},
            ),
            ("robotics_execute", {}),
            ("arbitrary_function", {}),
        ]:
            with self.subTest(name=name, arguments=arguments):
                self.assertFalse((await call(name, arguments))["ok"])

    async def test_hosted_continuation_uses_same_catalog_and_environment(self):
        first = SimpleNamespace(
            status="requires_action",
            id="turn1",
            environment_id="env1",
            steps=[
                SimpleNamespace(
                    type="function_call",
                    id="call1",
                    name="robotics_capabilities",
                    arguments={},
                )
            ],
        )
        final = SimpleNamespace(status="completed", output_text="Done")
        with patch(
            "robotics_tools.hosted.call",
            return_value={"ok": True, "result": {"scope": "test"}},
        ):
            client = SimpleNamespace(interactions=SimpleNamespace())
            from unittest.mock import Mock

            client.interactions.create = Mock(side_effect=[first, final])
            self.assertEqual(await run(client, "Describe capabilities", 2), "Done")
        requests = client.interactions.create.call_args_list
        self.assertEqual(requests[0].kwargs["tools"], requests[1].kwargs["tools"])
        self.assertEqual(requests[1].kwargs["environment"], "env1")
        self.assertEqual(requests[1].kwargs["previous_interaction_id"], "turn1")
        self.assertEqual(requests[1].kwargs["input"][0]["call_id"], "call1")
        self.assertEqual(
            [t["name"] for t in function_tools()], [t["name"] for t in definitions()]
        )

    async def test_mcp_handshake_discovery_errors_and_json_results(self):
        params = StdioServerParameters(
            command=str(ROOT / "bin/rua-tools"), args=["mcp"]
        )
        async with stdio_client(params) as (reader, writer):
            async with ClientSession(reader, writer) as session:
                await session.initialize()
                tools = await session.list_tools()
                self.assertEqual(
                    {t.name for t in tools.tools}, {t["name"] for t in definitions()}
                )
                result = await session.call_tool("robotics_capabilities", {})
                self.assertFalse(result.isError)
                self.assertTrue(result.structuredContent["ok"])
                calibration = await session.call_tool(
                    "robotics_calibration", {"target": "simulation"}
                )
                self.assertFalse(calibration.isError)
                self.assertFalse(
                    calibration.structuredContent["result"][
                        "physical_calibration_applied"
                    ]
                )
                bad = await session.call_tool(
                    "robotics_inspect", {"episode_id": "../escape"}
                )
                self.assertTrue(bad.isError)


class IntegrityTests(unittest.TestCase):
    def test_cli_runs_from_another_directory_with_clean_json_stdout(self):
        completed = subprocess.run(
            [
                str(ROOT / "bin/rua-tools"),
                "call",
                "robotics_capabilities",
                "--json",
                "{}",
            ],
            cwd=tempfile.gettempdir(),
            capture_output=True,
            text=True,
            check=True,
        )
        self.assertTrue(json.loads(completed.stdout)["ok"])

    def test_environment_manifests_reject_mutation_and_path_escape(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)
            (path / "scene.json").write_text("{}")
            seal(path, "environment-manifest.json", {"scene.json"})
            self.assertEqual(
                verified_files(
                    path, "environment-manifest.json", {"scene.json"}, {"scene.json"}
                ),
                {"scene.json"},
            )
            (path / "scene.json").write_text('{"edited":true}')
            with self.assertRaises(ValueError):
                verified_files(
                    path, "environment-manifest.json", {"scene.json"}, {"scene.json"}
                )
        with self.assertRaises(ValueError):
            episode_path("../..")


class TraceTests(unittest.IsolatedAsyncioTestCase):
    async def test_tool_timings_notes_and_html_report(self):
        import uuid

        session = "trace-test-" + uuid.uuid4().hex
        with patch.object(tracing, "SESSION", session):
            note = await call(
                "robotics_trace_note",
                {"phase": "planning", "summary": "Preview candidate <A> before moving"},
            )
            self.assertTrue(note["ok"])
            self.assertEqual(note["trace_session"], session)
            tracing.record(
                "provider_event",
                phase="test",
                provider_event={
                    "api_key": "secret-value",
                    "usage": {"input_tokens": 4},
                },
            )
            report = tracing.report()
            events = [
                json.loads(line)
                for line in Path(report["events_path"]).read_text().splitlines()
            ]
            self.assertTrue(all(e["timestamp"].endswith("+00:00") for e in events))
            self.assertTrue(
                any(
                    e["event"] == "tool_completed" and e["duration_s"] >= 0
                    for e in events
                )
            )
            self.assertIn("robotics_trace_note", report["duration_by_activity_s"])
            self.assertNotIn("secret-value", Path(report["events_path"]).read_text())
            self.assertIn("input_tokens", Path(report["events_path"]).read_text())
            self.assertTrue(Path(report["review"]).is_file())

    async def test_cancelled_tool_records_cancellation_and_propagates(self):
        import uuid

        session = "cancel-test-" + uuid.uuid4().hex
        with (
            patch.object(tracing, "SESSION", session),
            patch(
                "robotics_tools.operations.robotics_status",
                side_effect=asyncio.CancelledError,
            ),
        ):
            with self.assertRaises(asyncio.CancelledError):
                await call("robotics_status", {})
            events = [
                json.loads(line)
                for line in (tracing.directory() / "events.jsonl")
                .read_text()
                .splitlines()
            ]
            self.assertEqual(events[-1]["event"], "tool_cancelled")

    async def test_native_runner_attaches_tools_and_claude_default(self):
        codex = native_command("codex", "test goal")
        claude = native_command("claude", "test goal")
        self.assertIn("--json", codex)
        self.assertTrue(any("RUA_TRACE_SESSION" in arg for arg in codex))
        self.assertEqual(claude[claude.index("--model") + 1], "claude-haiku-5-5")
        config = json.loads(claude[claude.index("--mcp-config") + 1])
        self.assertEqual(config["mcpServers"]["rua_robotics"]["args"], ["mcp"])

    async def test_native_provider_stream_is_timestamped(self):
        import sys
        import uuid
        from robotics_tools.runner import native_run

        session = "native-test-" + uuid.uuid4().hex
        event = {
            "type": "item.completed",
            "item": {
                "type": "reasoning",
                "text": "Check geometry before proposing a route",
            },
        }
        command = [sys.executable, "-c", "print(" + repr(json.dumps(event)) + ")"]
        with (
            patch.object(tracing, "SESSION", session),
            patch("robotics_tools.runner.native_command", return_value=command),
        ):
            await native_run("codex", "test")
            entries = [
                json.loads(line)
                for line in (tracing.directory() / "events.jsonl")
                .read_text()
                .splitlines()
            ]
            self.assertEqual(entries[0]["provider_event"], event)
            self.assertIn("timestamp", entries[0])

    async def test_report_keeps_completed_events_after_partial_tail(self):
        import uuid

        session = "partial-test-" + uuid.uuid4().hex
        with patch.object(tracing, "SESSION", session):
            tracing.record("test", summary="Complete event")
            with (tracing.directory() / "events.jsonl").open("a") as stream:
                stream.write('{"unfinished":')
            report = tracing.report()
            self.assertEqual(report["events"], 1)
            self.assertTrue(report["incomplete_tail"])


if __name__ == "__main__":
    unittest.main()
