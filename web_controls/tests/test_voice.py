"""Voice grammar, one-shot confirmation and transcription without hardware."""

import asyncio
import json
import tempfile
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import AsyncMock, Mock, patch

from google.genai import types

from web_controls.gemini_bridge import GateError
from web_controls.service import Controller, PanelError
from web_controls.robot_learning import RobotMemory
from web_controls.voice import MAX_AUDIO_BYTES, parse_command, transcribe
from .test_arm_control_panel import feedback


class GrammarTests(unittest.TestCase):
    def test_draft_and_physical_units_are_distinct(self):
        self.assertEqual(parse_command("Please draft left five millimeters.")["delta_mm"], [0.,5.,0.])
        self.assertEqual(parse_command("rotate wrist pitch minus 1.5 degrees")["joint"], 3)
        self.assertEqual(parse_command("close gripper five percent")["delta"], -.05)
        self.assertEqual(parse_command("stop and hold")["kind"], "stop")
        self.assertEqual(parse_command("capture live pose")["kind"], "capture_waypoint")

    def test_out_of_bounds_multiple_and_power_commands_are_rejected(self):
        for text in ("draft up 11 mm", "rotate base plus 6 degrees", "close gripper 10 percent",
                     "draft down 0 mm", "rotate base plus -2 degrees", "enable", "torque off",
                     "home", "confirm", "draft up 5 mm and close gripper 5 percent",
                     "stop and rotate base plus 2 degrees", "move up 5 mm", ""):
            with self.subTest(text=text), self.assertRaises(GateError): parse_command(text)

    def test_gemini_request_keeps_task_text_after_polite_prefix(self):
        self.assertEqual(parse_command("Please ask Gemini Inspect the scoop")["task"], "Inspect the scoop")


class ReviewTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.directory = tempfile.TemporaryDirectory(); self.addCleanup(self.directory.cleanup)
        self.arm = feedback(mode="holding", gripper_opening=.3)
        self.result = SimpleNamespace(completed=True, was_limited=False, outcome=SimpleNamespace(value="completed"),
            detail=None, record=SimpleNamespace(model_dump=lambda **_: {"test":"synthetic"}))
        self.motor = SimpleNamespace(move_to_joints=AsyncMock(return_value=self.result),set_gripper=AsyncMock(return_value=self.result))
        self.c = Controller("unused"); self.c.owner="owner-session"; self.c.heartbeat=time.monotonic()
        self.c.station = SimpleNamespace(lease_lost=asyncio.Event(), state=AsyncMock(side_effect=lambda:SimpleNamespace(arms=[self.arm])),
            arm=lambda _:SimpleNamespace(stop=AsyncMock(return_value=self.result)))
        self.c.lease = SimpleNamespace(arm=lambda _:self.motor)
        self.c.camera=b"synthetic jpeg"; self.c.camera_error=None; self.c.camera_time=time.monotonic(); self.c.camera_source_time=time.time()
        self.c.gemini.memory=RobotMemory(Path(self.directory.name)/"memory.sqlite3")

    async def review(self):
        return await self.c.action(dict(action="voice_review",text="rotate base plus one degree",revision=7),"owner-session")

    async def test_review_does_not_move_and_confirmation_is_single_use(self):
        reviewed=await self.review(); self.motor.move_to_joints.assert_not_awaited()
        result=await self.c.action(dict(action="voice_confirm",confirmation_token=reviewed["confirmation_token"]),"owner-session")
        self.assertEqual(result["outcome"],"completed"); self.motor.move_to_joints.assert_awaited_once()
        with self.assertRaises(PanelError):
            await self.c.action(dict(action="voice_confirm",confirmation_token=reviewed["confirmation_token"]),"owner-session")
        self.assertEqual(self.c.gemini.memory.status()["episodes"],1)

    async def test_other_session_cannot_consume_review(self):
        reviewed=await self.review()
        with self.assertRaises(PanelError):
            await self.c.action(dict(action="voice_confirm",confirmation_token=reviewed["confirmation_token"]),"different-session")
        self.assertIsNotNone(self.c.voice.pending); self.motor.move_to_joints.assert_not_awaited()

    async def test_delayed_old_cancel_does_not_cancel_a_new_review(self):
        old=await self.review(); new=await self.review()
        await self.c.action(dict(action="voice_cancel",confirmation_token=old["confirmation_token"]),"owner-session")
        self.assertEqual(self.c.voice.pending["token"],new["confirmation_token"])

    async def test_stop_invalidates_review(self):
        reviewed=await self.review(); await self.c.halt()
        with self.assertRaises(PanelError):
            await self.c.action(dict(action="voice_confirm",confirmation_token=reviewed["confirmation_token"]),"owner-session")
        self.motor.move_to_joints.assert_not_awaited()

    async def test_expired_review_cannot_move(self):
        reviewed=await self.review(); self.c.voice.pending["expires"]=time.monotonic()-1
        with self.assertRaisesRegex(PanelError,"expired"):
            await self.c.action(dict(action="voice_confirm",confirmation_token=reviewed["confirmation_token"]),"owner-session")
        self.motor.move_to_joints.assert_not_awaited()

    async def test_intervening_joint_change_is_rejected(self):
        reviewed=await self.review(); self.arm=self.arm.model_copy(update={"measured_joints":[.1,0.,0.,0.,0.]})
        with self.assertRaisesRegex(PanelError,"moved"):
            await self.c.action(dict(action="voice_confirm",confirmation_token=reviewed["confirmation_token"]),"owner-session")
        self.motor.move_to_joints.assert_not_awaited()

    async def test_missing_camera_and_stale_heartbeat_block_live_review(self):
        self.c.camera_source_time=time.time()-5
        with self.assertRaisesRegex(PanelError,"timestamp"):await self.review()
        self.c.camera_source_time=time.time();self.c.heartbeat=time.monotonic()-3
        with self.assertRaisesRegex(PanelError,"Enable manual"):await self.review()

    async def test_offline_draft_review_does_not_read_arm(self):
        self.c.owner=None
        result=await self.c.action(dict(action="voice_review",text="draft up five mm"),"owner-session")
        self.assertIsNone(result["confirmation_token"]);self.c.station.state.assert_not_awaited()


class TranscriptionTests(unittest.IsolatedAsyncioTestCase):
    async def test_transcription_only_returns_text_and_handles_safari_container(self):
        bridge=SimpleNamespace(key="synthetic-test-key",safe_error=str)
        response=SimpleNamespace(candidates=[SimpleNamespace(finish_reason=types.FinishReason.STOP)],
            text=json.dumps(dict(text="Draft up five millimeters",speech_present=True,multiple_speakers=False)))
        client=SimpleNamespace(aio=SimpleNamespace(models=SimpleNamespace(generate_content=AsyncMock(return_value=response)),aclose=AsyncMock()),close=Mock())
        with patch("google.genai.Client",return_value=client):
            result=await transcribe(bridge,b"synthetic audio","audio/mp4;codecs=mp4a.40.2")
        self.assertEqual(result["transcript"],"Draft up five millimeters")
        self.assertNotIn("intent",result)
        self.assertEqual(client.aio.models.generate_content.await_args.kwargs["contents"].parts[0].inline_data.mime_type,"audio/m4a")
        client.aio.aclose.assert_awaited_once()

    async def test_invalid_audio_never_calls_google(self):
        bridge=SimpleNamespace(key="synthetic-test-key",safe_error=str)
        with patch("google.genai.Client") as client:
            for audio,mime in ((b"","audio/wav"),(b"a"*(MAX_AUDIO_BYTES+1),"audio/wav"),(b"a","text/html")):
                with self.assertRaises(GateError):await transcribe(bridge,audio,mime)
            client.assert_not_called()


if __name__=="__main__":unittest.main()
