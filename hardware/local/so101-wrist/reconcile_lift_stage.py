"""Verify the stage is at rest, then disable after the aborted no-motion attempt."""

import asyncio
import json
from pathlib import Path

from hebbian_rua.client.station_client import StationClient


PLAN = json.loads((Path(__file__).parent / "first-lift-plan.json").read_text())


def max_error(a, b):
    return max(abs(x - y) for x, y in zip(a, b))


async def main():
    async with StationClient("http://127.0.0.1:8792") as station:
        await station.connect()
        state = await station.state()
        arm_state = state.arms[0]
        if state.robot != "so101-5B7B015191":
            raise RuntimeError("Robot identity mismatch; refusing disable")
        if arm_state.mode != "holding" or arm_state.fault or arm_state.interlocks or arm_state.active_trip or arm_state.active_command:
            raise RuntimeError("Arm state is not clean holding; refusing disable")
        if max_error(arm_state.measured_joints, PLAN["start_joints"]) > 0.035:
            raise RuntimeError("Arm is not at verified plan start; refusing disable")
        if arm_state.tool is None or arm_state.tool.position[2] >= 0.035:
            raise RuntimeError("Tool is elevated; refusing disable")
        result = await station.arm("arm").disable(expected_revision=arm_state.revision)
        final = await station.state()
        record = {
            "before": arm_state.model_dump(mode="json"),
            "disable_result": result.record.model_dump(mode="json"),
            "after": final.model_dump(mode="json"),
            "disabled": final.arms[0].mode == "disabled",
        }
        print(json.dumps(record, indent=2))
        if not record["disabled"]:
            raise RuntimeError("Disable did not leave station reporting disabled")


if __name__ == "__main__":
    asyncio.run(main())
