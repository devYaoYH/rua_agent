"""USB Android camera photos over MCP or the local CLI; no companion app needed."""

import argparse
import io
import json
import os
import re
import shlex
import shutil
import subprocess
import threading
import time
import uuid
from datetime import datetime, timezone
from pathlib import Path

from PIL import Image as PILImage, ImageOps

ROOT = Path(__file__).resolve().parents[1]
MEDIA = "content://media/external/images/media"
CAPTURE_LOCK = threading.Lock()


class CaptureError(RuntimeError):
    pass


def adb(*args, timeout=15):
    executable = os.environ.get("ADB_PATH") or shutil.which("adb")
    if not executable:
        for candidate in (
            Path.home() / "Library/Android/sdk/platform-tools/adb",
            Path("/opt/homebrew/bin/adb"),
            Path("/usr/local/bin/adb"),
            Path.home() / "Android/Sdk/platform-tools/adb",
        ):
            if candidate.is_file():
                executable = str(candidate)
                break
    if not executable:
        raise CaptureError(
            "ADB not found. Install Android SDK platform-tools or set ADB_PATH."
        )
    try:
        result = subprocess.run(
            [executable, *args], capture_output=True, timeout=timeout, check=False
        )
    except (OSError, subprocess.TimeoutExpired) as exc:
        raise CaptureError(f"ADB failed: {exc}") from exc
    if result.returncode:
        message = (result.stderr or result.stdout).decode(errors="replace").strip()
        raise CaptureError(f"ADB failed: {message}")
    return result.stdout


def devices():
    """List ADB transports, including unauthorized/offline devices for diagnosis."""
    result = []
    for line in adb("devices", "-l").decode().splitlines():
        parts = line.split()
        if len(parts) < 2 or line.startswith(("List of devices", "*")):
            continue
        details = dict(p.split(":", 1) for p in parts[2:] if ":" in p)
        usb_location = details.pop("usb", None)
        result.append(
            {
                "serial": parts[0],
                "state": parts[1],
                **details,
                "usb": usb_location is not None,
                "usb_location": usb_location,
            }
        )
    return {
        "devices": result,
        "guidance": (
            "Connect a USB data cable, enable USB debugging, unlock the phone and accept "
            "its RSA authorization prompt. Camera capture requires an authorized USB transport."
        ),
    }


def select_device(serial=None):
    attached = devices()["devices"]
    candidates = [d for d in attached if d["usb"] and d["state"] == "device"]
    if serial is not None:
        candidates = [d for d in candidates if d["serial"] == serial]
    if not candidates:
        states = ", ".join(f"{d['serial']}: {d['state']}" for d in attached) or "none"
        raise CaptureError(
            f"No matching authorized USB device (ADB transports: {states}). "
            "Reconnect a USB data cable, enable USB debugging, unlock the phone and accept the RSA prompt."
        )
    if len(candidates) != 1:
        raise CaptureError(
            "Multiple USB devices are connected; specify serial from adb_devices."
        )
    return candidates[0]["serial"]


def shell(serial, *args, timeout=15):
    # ADB shell still uses a remote shell: quote each argument there as well.
    return adb("-s", serial, "shell", shlex.join(args), timeout=timeout).decode(
        errors="replace"
    )


def camera_images(serial):
    text = shell(
        serial,
        "content",
        "query",
        "--uri",
        MEDIA,
        "--projection",
        "_id:_data",
        "--where",
        "_data LIKE '%/DCIM/%'",
        "--sort",
        "_id DESC",
    )
    if "No result found" in text:
        return []
    rows = []
    for line in text.splitlines():
        match = re.match(r"Row: \d+ _id=(\d+), _data=(.+)$", line.strip())
        if match:
            rows.append((int(match[1]), match[2]))
    if not rows:
        raise CaptureError(f"Cannot read camera MediaStore entries: {text[:600]}")
    return rows


def photo(serial=None, warmup_seconds=3.0, timeout_seconds=20.0):
    """Open still camera, press its camera key once, and retrieve a fresh DCIM image."""
    with CAPTURE_LOCK:
        return _photo(serial, warmup_seconds, timeout_seconds)


def _photo(serial, warmup_seconds, timeout_seconds):
    if not 0 <= warmup_seconds <= 15 or not 1 <= timeout_seconds <= 60:
        raise CaptureError("warmup_seconds must be 0–15; timeout_seconds must be 1–60.")
    serial = select_device(serial)
    baseline = max((row[0] for row in camera_images(serial)), default=-1)
    launch = shell(
        serial,
        "am",
        "start",
        "-W",
        "-a",
        "android.media.action.STILL_IMAGE_CAMERA",
        timeout=30,
    )
    if "Error:" in launch or "Exception" in launch:
        raise CaptureError(f"Cannot open the still camera: {launch.strip()}")
    time.sleep(warmup_seconds)
    # Take a second baseline after launch to avoid returning an older, delayed scan.
    baseline = max(baseline, max((row[0] for row in camera_images(serial)), default=-1))
    captured_at = datetime.now(timezone.utc).isoformat()
    shell(serial, "input", "keyevent", "KEYCODE_CAMERA")
    deadline = time.monotonic() + timeout_seconds
    last_error = "No new camera image appeared in MediaStore."
    while time.monotonic() < deadline:
        for media_id, remote_path in sorted(camera_images(serial), reverse=True):
            if media_id <= baseline:
                continue
            try:
                raw = adb("-s", serial, "exec-out", shlex.join(["cat", remote_path]))
                with PILImage.open(io.BytesIO(raw)) as source:
                    source.load()  # Reject partial writes and non-image error output.
                    extension = {"JPEG": ".jpg", "PNG": ".png", "WEBP": ".webp"}.get(
                        source.format
                    )
                    if extension is None:
                        raise CaptureError(
                            f"Unsupported camera image format: {source.format}"
                        )
                    width, height = source.size
                    preview = ImageOps.exif_transpose(source).convert("RGB")
                    preview.thumbnail((1600, 1600))
                    output = io.BytesIO()
                    preview.save(output, format="JPEG", quality=85)
            except (CaptureError, OSError, ValueError) as exc:
                last_error = str(exc)
                continue
            folder = (
                Path(os.environ.get("ADB_CAPTURE_DIR", ROOT / "runs/adb-camera"))
                .expanduser()
                .resolve()
            )
            folder.mkdir(parents=True, exist_ok=True)
            stem = (
                datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S")
                + "-"
                + uuid.uuid4().hex[:8]
            )
            path = folder / (stem + extension)
            path.write_bytes(raw)
            metadata = {
                "path": str(path),
                "serial": serial,
                "source": "camera_photo",
                "captured_at": captured_at,
                "retrieved_at": datetime.now(timezone.utc).isoformat(),
                "width": width,
                "height": height,
                "bytes": len(raw),
                "device_path": remote_path,
                "media_id": media_id,
            }
            path.with_suffix(".json").write_text(json.dumps(metadata, indent=2) + "\n")
            return metadata, output.getvalue()
        time.sleep(0.5)
    raise CaptureError(
        f"No fresh camera photo retrieved within {timeout_seconds}s. {last_error} "
        "Unlock the phone, finish camera permissions/setup and ensure its camera app "
        "responds to KEYCODE_CAMERA and saves photos under DCIM. No old photo was returned."
    )


def serve():
    from mcp import types
    from mcp.server.fastmcp import FastMCP, Image

    server = FastMCP(
        "adb-camera",
        instructions=(
            "Capture real camera photos from an authorized USB Android device. "
            "Use adb_devices first. Captures open the still camera, press the shutter once "
            "and leave the original photo on the phone. No screenshots are exposed."
        ),
    )

    @server.tool(
        annotations=types.ToolAnnotations(readOnlyHint=True, openWorldHint=True)
    )
    def adb_devices() -> dict:
        """List connected ADB transports, USB status and authorization state."""
        return devices()

    @server.tool(
        annotations=types.ToolAnnotations(
            readOnlyHint=False,
            destructiveHint=False,
            idempotentHint=False,
            openWorldHint=True,
        )
    )
    def adb_camera_photo(
        serial: str | None = None,
        warmup_seconds: float = 3,
        timeout_seconds: float = 20,
    ) -> list:
        """Open the still camera and take one fresh photo on the USB phone.

        Return local original-photo metadata and an EXIF-oriented JPEG preview.
        Uses the camera app's current lens/settings; requires an unlocked phone
        with initial camera permissions completed. Specify serial if several
        USB phones are connected. Never returns a pre-existing photo on timeout.
        """
        metadata, preview = photo(serial, warmup_seconds, timeout_seconds)
        return [
            types.TextContent(type="text", text=json.dumps(metadata)),
            Image(data=preview, format="jpeg"),
        ]

    server.run(transport="stdio")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    sub.add_parser("mcp")
    sub.add_parser("devices")
    capture = sub.add_parser("photo")
    capture.add_argument("--serial")
    capture.add_argument("--warmup-seconds", type=float, default=3)
    capture.add_argument("--timeout-seconds", type=float, default=20)
    args = parser.parse_args()
    if args.command == "mcp":
        serve()
        return
    try:
        result = (
            devices()
            if args.command == "devices"
            else photo(args.serial, args.warmup_seconds, args.timeout_seconds)[0]
        )
        print(json.dumps(result, indent=2))
    except CaptureError as exc:
        parser.exit(1, f"{exc}\n")


if __name__ == "__main__":
    main()
