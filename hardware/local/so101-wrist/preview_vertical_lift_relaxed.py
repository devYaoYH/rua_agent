"""Read-only position-only previews for vertical tool lifts."""

import asyncio
import json
from datetime import datetime, timezone
from pathlib import Path

from hebbian_rua.client.station_client import StationClient


ROOT = Path(__file__).resolve().parent
REPORT = ROOT / "vertical-lift-preview-relaxed.json"


async def main() -> None:
    async with StationClient("http://127.0.0.1:8792") as station:
        await station.connect()
        state = await station.state()
        arm = await station.resolve_arm_name("arm")
        arm_state = await station.arm(arm).state()
        tool = arm_state.tool
        previews = {}
        if tool is None:
            previews["error"] = "No tool pose reported; preview skipped."
        else:
            for lift in (0.04, 0.06):
                target = [tool.position[0], tool.position[1], tool.position[2] + lift]
                answer = await station.arm(arm).preview_pose(target, orientation=None)
                previews[f"{int(lift * 1000)}mm"] = {
                    "requested_position": target,
                    "requested_orientation": None,
                    "answer": answer.model_dump(mode="json"),
                }

        report = {
            "captured_at_utc": datetime.now(timezone.utc).isoformat(),
            "station_url": "http://127.0.0.1:8792",
            "arm": arm,
            "station_state": state.model_dump(mode="json"),
            "arm_state": arm_state.model_dump(mode="json"),
            "previews": previews,
            "scope": "Read-only state and position-only pose preview; no lease or motion command.",
        }
        REPORT.write_text(json.dumps(report, indent=2) + "\n")
        print(json.dumps(report, indent=2))


if __name__ == "__main__":
    asyncio.run(main())
