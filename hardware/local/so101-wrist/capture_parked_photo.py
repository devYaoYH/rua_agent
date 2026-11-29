"""Capture one fresh USB wrist-camera frame while the arm is parked."""

import asyncio
import json
import time
from pathlib import Path

from application.usb import snapshot


OUTPUT = Path(__file__).parent / "stage-first-lift.jpg"


async def main():
    image, captured = await snapshot("usb:0")
    OUTPUT.write_bytes(image)
    print(json.dumps({"path": str(OUTPUT), "captured_unix_seconds": captured, "bytes": len(image)}))


if __name__ == "__main__":
    asyncio.run(main())
