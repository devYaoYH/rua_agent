"""Tool-chain wiring and escalation, without cloud calls or physical arm motion."""

import base64
import io
import json
import tempfile
import unittest
from datetime import datetime, timezone
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import AsyncMock, Mock, patch

from PIL import Image

from application.contracts import Capture, Reconstruction, digest, save
from application.orchestration_agent import HARDWARE_ALLOWED, ALLOWED, turn
from application.orchestrator import Application
from hardware.execute import ReplanRequired, StopUnconfirmed
from robotics_tools import operations
from robotics_tools.catalog import call, definitions
from robotics_tools.hosted import function_result, function_tools


def jpeg():
    output = io.BytesIO()
    Image.new("RGB", (64, 48), "blue").save(output, format="JPEG")
    return output.getvalue()


class OrchestrationTools(unittest.IsolatedAsyncioTestCase):
    async def test_adb_capture_and_hosted_model_keep_provenance_and_capture_identity(
        self,
    ):
        with tempfile.TemporaryDirectory() as tmp:
            runs = Path(tmp)
            original = runs / "phone.jpg"
            original.write_bytes(jpeg())
            config = runs / "arm.json"
            config.write_text("{}")
            capture_dir = runs / "tools-capture-source"
            capture_dir.mkdir()
            capture = Capture(
                source="station",
                camera="usb:0",
                robot="so101-test",
                captured_s=datetime.now(timezone.utc).timestamp(),
                joints=[0] * 5,
                jaw=0.5,
                tool_m=[0.15, 0, 0.1],
                config_sha256=digest(config.read_bytes()),
                calibration_sha256="calibration",
                station_configuration="station-config",
            )
            save(capture_dir / "capture.json", capture)
            (capture_dir / "photo.jpg").write_bytes(jpeg())
            operations.seal(
                capture_dir, "capture-manifest.json", operations.CAPTURE_FILES
            )
            metadata = {
                "path": str(original),
                "serial": "phone",
                "captured_at": datetime.now(timezone.utc).isoformat(),
            }
            scene = Reconstruction(
                table_z_m=0, obstacles=[], uncertainties=["unsurveyed scale"]
            )
            with (
                patch.object(operations, "RUNS", runs),
                patch(
                    "robotics_tools.adb_capture.photo", return_value=(metadata, jpeg())
                ),
                patch(
                    "application.agent.reconstruct", return_value=scene
                ) as reconstruct,
                patch.object(operations, "calibrated_config", return_value=config),
            ):
                photo = await call("adb_camera_photo", {})
                self.assertTrue(photo["ok"], photo)
                self.assertEqual(
                    base64.b64decode(photo["result"]["image"]["data"]), jpeg()
                )
                photo_id = photo["result"]["episode_id"]
                self.assertFalse(photo["result"]["calibrated_for_execution"])
                result = await call(
                    "robotics_reconstruct",
                    {
                        "episode_id": capture_dir.name,
                        "scene_photo_episode_id": photo_id,
                    },
                )
                self.assertTrue(result["ok"], result)
                data = result["result"]
                self.assertNotEqual(data["capture_id"], capture_dir.name)
                self.assertEqual(data["capture_id"], data["episode_id"])
                self.assertEqual(data["source_capture_id"], capture_dir.name)
                self.assertEqual(data["scene"], scene.model_dump(mode="json"))
                self.assertIn(
                    "unsynchronized", reconstruct.call_args.kwargs["overview_context"]
                )
                reconstructed_dir = runs / data["capture_id"]
                names = operations.verified_files(
                    reconstructed_dir,
                    "capture-manifest.json",
                    operations.CAPTURE_FILES,
                    {"capture.json", "photo.jpg"},
                )
                self.assertIn("scene-context.json", names)
                preserved = Capture.model_validate_json(
                    (reconstructed_dir / "capture.json").read_bytes()
                )
                self.assertEqual(preserved, capture)
                # A changed phone image must never enter a subsequent reconstruction.
                (runs / photo_id / "photo.jpg").write_bytes(b"changed")
                bad = await call(
                    "robotics_reconstruct",
                    {
                        "episode_id": capture_dir.name,
                        "scene_photo_episode_id": photo_id,
                    },
                )
                self.assertFalse(bad["ok"])
                self.assertIn("changed", bad["error"]["message"])

    async def test_execution_failures_return_structured_recovery_to_orchestrator(self):
        for exception, ready in [
            (ReplanRequired("tool drift"), True),
            (StopUnconfirmed("no stop ACK"), False),
        ]:
            with self.subTest(ready=ready), tempfile.TemporaryDirectory() as tmp:
                runs = Path(tmp)
                episode = runs / "tools-submission-test"
                episode.mkdir()
                (episode / "request.txt").write_text("Move 20 mm left")
                save(episode / "route.json", {"targets_m": [[0.1, 0.02, 0.2]]})
                save(
                    episode / "replan-request.json",
                    {"ready_for_planning": ready, "completed_moves": [1]},
                )
                save(episode / "execution-started.json", {})
                with (
                    patch.object(operations, "RUNS", runs),
                    patch("hardware.execute.run", AsyncMock(side_effect=exception)),
                ):
                    result = await call(
                        "robotics_execute", {"episode_id": episode.name}
                    )
                self.assertFalse(result["ok"])
                escalation = result["escalation"]
                self.assertEqual(
                    escalation["status"],
                    "replan_required" if ready else "operator_required",
                )
                self.assertEqual(escalation["completed_moves"], [1])
                self.assertEqual(escalation["absolute_targets_m"], [[0.1, 0.02, 0.2]])
                self.assertFalse(escalation["automatic_resume"])
                self.assertEqual(
                    json.loads(
                        (episode / "orchestration-escalation.json").read_bytes()
                    ),
                    escalation,
                )
                continuation = function_result("robotics_execute", "call", result)
                self.assertEqual(continuation["result"]["escalation"], escalation)

    def test_main_hardware_agent_exposes_all_five_capabilities(self):
        required = {
            "robotics_calibration",
            "robotics_joint_state",
            "robotics_wrist_move",
            "adb_devices",
            "adb_camera_photo",
            "robotics_reconstruct",
            "robotics_build_environment",
            "robotics_simulate",
            "robotics_inspect",
            "robotics_preflight",
            "robotics_execute",
            "robotics_stop",
        }
        self.assertTrue(required <= HARDWARE_ALLOWED)
        self.assertTrue(required <= {tool["name"] for tool in function_tools()})
        self.assertNotIn("robotics_execute", ALLOWED)
        by_name = {tool["name"]: tool for tool in definitions()}
        self.assertTrue(by_name["adb_camera_photo"]["annotations"]["openWorldHint"])
        self.assertFalse(by_name["adb_camera_photo"]["annotations"]["destructiveHint"])


class ApplicationBoundary(unittest.IsolatedAsyncioTestCase):
    def app(self):
        app = Application.__new__(Application)
        app.target = "hardware"
        app.mcp = SimpleNamespace(
            invoke=AsyncMock(return_value={"ok": True, "result": {}})
        )
        app.state = {"submissions": [], "escalation": None}
        return app

    async def test_hardware_target_and_execution_review_are_enforced(self):
        app = self.app()
        await app.invoke("robotics_joint_state", {})
        app.mcp.invoke.assert_awaited_once_with(
            "robotics_joint_state", {"target": "hardware"}
        )
        result = await app.invoke("robotics_execute", {"episode_id": "unreviewed"})
        self.assertFalse(result["ok"])
        app.state["submissions"] = [{"id": "reviewed", "inspected": True}]
        result = await app.invoke("robotics_execute", {"episode_id": "reviewed"})
        self.assertTrue(result["ok"])
        self.assertFalse((await app.invoke("robotics_mock_execute", {}))["ok"])
        self.assertFalse(
            (await app.invoke("robotics_capture", {"source": "mock"}))["ok"]
        )

    async def test_operator_escalation_blocks_more_motion_and_preserves_stop(self):
        app = self.app()
        app.state["escalation"] = {"status": "operator_required"}
        for tool in (
            "robotics_jog_joint",
            "robotics_wrist_move",
            "robotics_execute",
            "robotics_arm_power",
        ):
            self.assertFalse((await app.invoke(tool, {}))["ok"])
        app.mcp.invoke.assert_not_awaited()
        self.assertTrue((await app.invoke("robotics_stop", {}))["ok"])

    async def test_hosted_agent_receives_camera_image_then_execution_escalation(self):
        tools = [tool for tool in function_tools() if tool["name"] in HARDWARE_ALLOWED]
        import hashlib

        app = self.app()
        app.api_key = "test-key"
        app.agent_state = {
            "interaction_id": "previous",
            "environment_id": "remote-env",
            "target": "hardware",
            "tools_sha256": hashlib.sha256(
                json.dumps(tools, sort_keys=True).encode()
            ).hexdigest(),
        }
        app.context = lambda: {"target": "hardware", "capture_id": None}
        app.update = app.event = app.persist = app.assistant = app.tool_result = Mock()
        app.mcp.wait = Mock()
        app.mcp.definitions = function_tools()
        app.invoke = AsyncMock(
            side_effect=[
                {
                    "ok": True,
                    "result": {
                        "image": {
                            "mimeType": "image/jpeg",
                            "data": base64.b64encode(jpeg()).decode(),
                        }
                    },
                },
                {
                    "ok": False,
                    "error": {"message": "drift"},
                    "escalation": {"status": "replan_required"},
                },
            ]
        )

        def action(id_, name):
            return SimpleNamespace(
                status="requires_action",
                id=id_,
                environment_id="remote-env",
                steps=[
                    SimpleNamespace(
                        type="function_call", id=id_ + "-call", name=name, arguments={}
                    )
                ],
            )

        client = SimpleNamespace(
            interactions=SimpleNamespace(
                create=Mock(
                    side_effect=[
                        action("photo", "adb_camera_photo"),
                        action("execution", "robotics_execute"),
                        SimpleNamespace(
                            status="completed",
                            id="final",
                            environment_id="remote-env",
                            output_text="Execution stopped; a new rehearsal is needed.",
                        ),
                    ]
                )
            )
        )
        manager = Mock()
        manager.__enter__ = Mock(return_value=client)
        manager.__exit__ = Mock(return_value=False)
        with patch("application.orchestration_agent.genai.Client", return_value=manager):
            await turn(app, "Capture the scene and execute my reviewed trajectory")
        requests = [item.kwargs for item in client.interactions.create.call_args_list]
        self.assertEqual(requests[1]["input"][0]["result"][1]["type"], "image")
        self.assertEqual(
            requests[2]["input"][0]["result"]["escalation"]["status"], "replan_required"
        )
        self.assertIn(
            "robotics_reconstruct", {tool["name"] for tool in requests[0]["tools"]}
        )


if __name__ == "__main__":
    unittest.main()
