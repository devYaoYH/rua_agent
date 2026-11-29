"""Regression checks for hosted tool handoff and the simulation application boundary."""

import unittest
import hashlib
import json
from types import SimpleNamespace
from unittest.mock import AsyncMock, Mock, patch

from application.orchestration_agent import ALLOWED, turn
from robotics_tools.hosted import function_tools, function_result


def application():
    return SimpleNamespace(
        api_key="test-key",
        agent_state={"interaction_id": "previous", "environment_id": "environment", "tools_sha256": hashlib.sha256(json.dumps([item for item in function_tools() if item["name"] in ALLOWED], sort_keys=True).encode()).hexdigest()},
        context=lambda: {"capture_id": "mock-capture"},
        update=Mock(),
        event=Mock(),
        persist=Mock(),
        assistant=Mock(),
        tool_result=Mock(),
        mcp=SimpleNamespace(wait=Mock(), definitions=function_tools()),
        invoke=AsyncMock(return_value={"ok": True, "result": {"mode": "simulation"}}),
    )


class HostedDemoTests(unittest.IsolatedAsyncioTestCase):
    def test_camera_result_is_valid_nested_multimodal_function_result(self):
        from google.genai._gaos.types.interactions.functionresultstep import FunctionResultStep

        response = {"ok": True, "result": {"camera": "overview", "image": {"data": "eA==", "mimeType": "image/jpeg"}}}
        value = function_result("robotics_control_camera", "camera-call", response)
        parsed = FunctionResultStep.model_validate(value)
        self.assertEqual(parsed.call_id, "camera-call")
        self.assertEqual(parsed.result[1].type, "image")
        self.assertIn("image", response["result"])

    async def test_background_poll_and_local_function_continuation(self):
        app = application()
        queued = SimpleNamespace(status="in_progress", id="waiting")
        action = SimpleNamespace(
            status="requires_action",
            id="first",
            environment_id="environment",
            steps=[
                SimpleNamespace(
                    type="function_call",
                    id="function1",
                    name="robotics_capabilities",
                    arguments={},
                )
            ],
        )
        complete = SimpleNamespace(
            status="completed",
            id="last",
            environment_id="environment",
            output_text="Capabilities checked.",
        )
        client = SimpleNamespace(
            interactions=SimpleNamespace(
                create=Mock(side_effect=[queued, complete]),
                get=Mock(return_value=action),
            )
        )
        manager = Mock()
        manager.__enter__ = Mock(return_value=client)
        manager.__exit__ = Mock(return_value=False)
        with (
            patch("application.orchestration_agent.genai.Client", return_value=manager),
            patch("application.orchestration_agent.asyncio.sleep", AsyncMock()),
        ):
            await turn(app, "Inspect this workspace", planning_only=True)
        app.invoke.assert_awaited_once_with("robotics_capabilities", {})
        requests = [item.kwargs for item in client.interactions.create.call_args_list]
        for request in requests:
            self.assertEqual(request["agent_config"], {"type": "antigravity", "model": "gemini-4-neon"})
            self.assertNotIn("robotics_arm_power", {tool["name"] for tool in request["tools"]})
        self.assertNotIn("previous_interaction_id", requests[0])
        self.assertTrue(all(request["background"] for request in requests))
        self.assertEqual(requests[1]["input"][0]["call_id"], "function1")
        self.assertEqual(requests[1]["previous_interaction_id"], "first")
        self.assertEqual(requests[0]["tools"], requests[1]["tools"])
        app.assistant.assert_called_once_with("Capabilities checked.")

    async def test_empty_final_response_is_a_failure(self):
        app = application()
        client = SimpleNamespace(
            interactions=SimpleNamespace(
                create=Mock(
                    return_value=SimpleNamespace(
                        status="completed",
                        id="empty",
                        environment_id="environment",
                        output_text="",
                    )
                )
            )
        )
        manager = Mock()
        manager.__enter__ = Mock(return_value=client)
        manager.__exit__ = Mock(return_value=False)
        with patch("application.orchestration_agent.genai.Client", return_value=manager):
            with self.assertRaisesRegex(RuntimeError, "empty final response"):
                await turn(app, "Plan a pickup")
        app.assistant.assert_not_called()

    def test_hosted_parameters_expand_references_and_tuple_items(self):
        tools = {item["name"]: item for item in function_tools()}
        scene = tools["robotics_build_environment"]["parameters"]["properties"]["scene"]
        point = scene["properties"]["obstacles"]["items"]["properties"]["center_m"]
        self.assertEqual(point["items"]["type"], "number")
        self.assertEqual(point["minItems"], 3)
        serialized = __import__("json").dumps(tools)
        self.assertNotIn('"$ref"', serialized)
        self.assertNotIn('"prefixItems"', serialized)

    def test_application_catalog_contains_simulated_pickup(self):
        self.assertIn("robotics_plan_pickup", ALLOWED)
        self.assertIn("robotics_mock_execute", ALLOWED)
        for name in (
            "robotics_execute",
            "robotics_preflight",
            "robotics_stop",
            "robotics_status",
        ):
            self.assertNotIn(name, ALLOWED)


if __name__ == "__main__":
    unittest.main()
