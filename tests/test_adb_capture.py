"""Camera freshness, USB selection, installation and actual MCP image transport."""

import io
import json
import os
import subprocess
import tempfile
import tomllib
import unittest
from pathlib import Path
from unittest.mock import patch

from mcp import ClientSession, StdioServerParameters
from mcp.client.stdio import stdio_client
from PIL import Image

from integrations.install_adb_camera import install
from robotics_tools import adb_capture as camera


class CameraTests(unittest.TestCase):
    def test_only_authorized_usb_devices_are_selected(self):
        output = (
            b"List of devices attached\n"
            b"phone device usb:123 product:test model:Test\n"
            b"other unauthorized usb:456\n"
            b"192.0.2.1:5555 device product:wireless\n"
            b"emulator-5554 device product:sdk\n"
        )
        with patch.object(camera, "adb", return_value=output):
            self.assertIs(camera.devices()["devices"][0]["usb"], True)
            self.assertEqual(camera.select_device(), "phone")
            with self.assertRaises(camera.CaptureError):
                camera.select_device("other")
            with self.assertRaises(camera.CaptureError):
                camera.select_device("192.0.2.1:5555")
        with patch.object(
            camera, "adb", return_value=output + b"second device usb:789\n"
        ):
            with self.assertRaisesRegex(camera.CaptureError, "Multiple"):
                camera.select_device()
            self.assertEqual(camera.select_device("second"), "second")

    def test_remote_arguments_are_quoted_and_provider_errors_are_not_empty_gallery(
        self,
    ):
        with patch.object(camera, "adb", return_value=b"") as run:
            camera.shell("phone", "cat", "/sdcard/DCIM/Camera/a; echo private.jpg")
        self.assertEqual(
            run.call_args.args[-1], "cat '/sdcard/DCIM/Camera/a; echo private.jpg'"
        )
        with patch.object(camera, "shell", return_value="Exception: Permission Denial"):
            with self.assertRaisesRegex(camera.CaptureError, "Cannot read"):
                camera.camera_images("phone")

    def test_stale_photos_are_never_returned(self):
        with (
            patch.object(camera, "select_device", return_value="phone"),
            patch.object(
                camera, "camera_images", return_value=[(10, "/sdcard/DCIM/old.jpg")]
            ),
            patch.object(camera, "shell"),
            patch.object(camera, "adb") as read,
            patch.object(camera.time, "sleep"),
            patch.object(camera.time, "monotonic", side_effect=[0, 0, 2]),
        ):
            with self.assertRaisesRegex(camera.CaptureError, "No fresh"):
                camera.photo(warmup_seconds=0, timeout_seconds=1)
        read.assert_not_called()

    def test_install_preserves_other_servers_and_is_idempotent(self):
        with tempfile.TemporaryDirectory() as tmp:
            home = Path(tmp)
            codex = home / ".codex/config.toml"
            codex.parent.mkdir()
            original = '# retained comment\nmodel = "existing"\n[mcp_servers.other]\ncommand = "other"\n'
            codex.write_text(original)
            antigravity = home / ".gemini/config/mcp_config.json"
            antigravity.parent.mkdir(parents=True)
            antigravity.write_text('{"mcpServers":{"other":{"command":"other"}}}')
            legacy = home / ".gemini/antigravity/mcp_config.json"
            legacy.parent.mkdir()
            legacy.touch()
            install(home)
            self.assertTrue(codex.read_text().startswith(original))
            self.assertIn("adb_camera", tomllib.loads(codex.read_text())["mcp_servers"])
            self.assertEqual(
                json.loads(antigravity.read_text())["mcpServers"]["other"],
                {"command": "other"},
            )
            backups = sorted(home.rglob("*.backup-*"))
            self.assertEqual(len(backups), 3)
            install(home)
            self.assertEqual(sorted(home.rglob("*.backup-*")), backups)
            self.assertTrue((home / ".codex/skills/adb-camera/SKILL.md").is_file())
            self.assertTrue(
                (home / ".gemini/config/skills/adb-camera/SKILL.md").is_file()
            )


class TransportTests(unittest.IsolatedAsyncioTestCase):
    async def test_real_mcp_returns_new_original_and_inline_image(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            source = io.BytesIO()
            Image.new("RGB", (32, 24), "blue").save(source, format="JPEG")
            raw = source.getvalue()
            (folder / "image.jpg").write_bytes(raw)
            fake = folder / "adb"
            fake.write_text("""#!/usr/bin/env python3
import os, pathlib, shlex, sys
root = pathlib.Path(os.environ["FAKE_ADB_ROOT"])
args = sys.argv[1:]
if args == ["devices", "-l"]:
    print("List of devices attached\\nphone device usb:123 model:Test")
elif args[2] == "shell":
    cmd = shlex.split(args[3])
    if cmd[:2] == ["content", "query"]:
        print("Row: 0 _id=10, _data=/sdcard/DCIM/Camera/old.jpg")
        if (root / "shutter").exists():
            print("Row: 1 _id=11, _data=/sdcard/DCIM/Camera/new photo.jpg")
    elif cmd[:2] == ["input", "keyevent"]:
        (root / "shutter").touch()
    elif cmd[:2] == ["am", "start"]:
        print("Status: ok")
    else:
        sys.exit(2)
elif args[2] == "exec-out":
    assert shlex.split(args[3]) == ["cat", "/sdcard/DCIM/Camera/new photo.jpg"]
    sys.stdout.buffer.write((root / "image.jpg").read_bytes())
else:
    sys.exit(2)
""")
            fake.chmod(0o755)
            environment = {
                **os.environ,
                "ADB_PATH": str(fake),
                "FAKE_ADB_ROOT": tmp,
                "ADB_CAPTURE_DIR": str(folder / "photos"),
            }
            params = StdioServerParameters(
                command=str(camera.ROOT / "bin/adb-capture"),
                args=["mcp"],
                env=environment,
                cwd=tempfile.gettempdir(),
            )
            async with stdio_client(params) as (reader, writer):
                async with ClientSession(reader, writer) as session:
                    await session.initialize()
                    tools = await session.list_tools()
                    self.assertEqual(
                        {t.name for t in tools.tools},
                        {"adb_devices", "adb_camera_photo"},
                    )
                    photo = next(t for t in tools.tools if t.name == "adb_camera_photo")
                    self.assertFalse(photo.annotations.readOnlyHint)
                    listing = await session.call_tool("adb_devices", {})
                    self.assertFalse(listing.isError)
                    result = await session.call_tool(
                        "adb_camera_photo", {"warmup_seconds": 0}
                    )
                    self.assertFalse(result.isError, result.content)
                    self.assertEqual(
                        [c.type for c in result.content], ["text", "image"]
                    )
                    metadata = json.loads(result.content[0].text)
                    self.assertEqual(metadata["media_id"], 11)
                    self.assertEqual(Path(metadata["path"]).read_bytes(), raw)
                    self.assertTrue(
                        Path(metadata["path"]).with_suffix(".json").is_file()
                    )
                    error = await session.call_tool(
                        "adb_camera_photo", {"serial": "absent"}
                    )
                    self.assertTrue(error.isError)
            completed = subprocess.run(
                [str(camera.ROOT / "bin/adb-capture"), "devices"],
                cwd=tmp,
                env=environment,
                capture_output=True,
                text=True,
                check=True,
            )
            self.assertEqual(
                json.loads(completed.stdout)["devices"][0]["serial"], "phone"
            )


if __name__ == "__main__":
    unittest.main()
