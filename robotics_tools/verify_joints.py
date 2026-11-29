"""Exercise every SO-101 control channel through real MCP against simulation only."""

import asyncio
import json

from mcp import ClientSession, StdioServerParameters
from mcp.client.stdio import stdio_client

from application.contracts import JOINTS, ROOT


async def main():
    report = {"transport": "MCP stdio", "target": "simulation", "checks": []}
    parameters = StdioServerParameters(
        command=str(ROOT / "bin/rua-tools"), args=["mcp"]
    )
    async with stdio_client(parameters) as streams:
        async with ClientSession(*streams) as session:
            await session.initialize()
            names = {item.name for item in (await session.list_tools()).tools}
            assert {
                "robotics_jog_joint",
                "robotics_set_gripper",
                "robotics_control_stop",
            } <= names

            async def invoke(name, arguments):
                response = await session.call_tool(
                    name, {"target": "simulation", **arguments}
                )
                payload = response.structuredContent
                assert payload["ok"], payload
                return payload["result"]

            initial = await invoke("robotics_joint_state", {})
            if initial["mode"] == "disabled":
                power = await invoke("robotics_arm_power", {"enabled": True})
                assert power["completed"], power
                initial = await invoke("robotics_joint_state", {})
            if initial["tool_m"][2] < 0.08:
                clearance = await invoke(
                    "robotics_jog_joint",
                    {"joint": "elbow_flex", "direction": "negative", "degrees": 30},
                )
                assert clearance["completed"] and not clearance["limited"], clearance
                report["checks"].append(
                    {"setup_clearance_tool_m": clearance["after"]["tool_m"]}
                )
                initial = await invoke("robotics_joint_state", {})
            for joint in JOINTS:
                current = await invoke("robotics_joint_state", {})
                low, high = current["joint_limits_degrees"][joint]
                angle = current["joints_degrees"][joint]
                first = "negative" if high - angle < angle - low else "positive"
                for direction in (
                    first,
                    "positive" if first == "negative" else "negative",
                ):
                    result = await invoke(
                        "robotics_jog_joint", {"joint": joint, "direction": direction}
                    )
                    assert result["completed"] and not result["limited"], result
                    measured = (
                        result["after"]["joints_degrees"][joint]
                        - result["before"]["joints_degrees"][joint]
                    )
                    expected = 6 if direction == "positive" else -6
                    assert abs(measured - expected) < 1.5, (joint, direction, measured)
                    report["checks"].append(
                        {
                            "joint": joint,
                            "direction": direction,
                            "requested_degrees": expected,
                            "measured_degrees": measured,
                        }
                    )
            for opening in (0.55, initial["gripper_opening"]):
                result = await invoke("robotics_set_gripper", {"opening": opening})
                assert result["completed"] and not result["limited"], result
                assert abs(result["after"]["gripper_opening"] - opening) < 0.05, result
                report["checks"].append(
                    {
                        "gripper_requested": opening,
                        "gripper_measured": result["after"]["gripper_opening"],
                    }
                )
            for camera in ("overview", "wrist"):
                frame = await session.call_tool(
                    "robotics_control_camera",
                    {"target": "simulation", "camera": camera},
                )
                assert not frame.isError, frame
                assert any(item.type == "image" for item in frame.content)
                report["checks"].append({"camera": camera, "image_returned": True})
            limit = await session.call_tool(
                "robotics_jog_joint",
                {"joint": "shoulder_pan", "direction": "positive", "degrees": 360},
            )
            assert limit.isError, limit
            report["checks"].append({"calibrated_limit_rejected": True})
            stale = await session.call_tool(
                "robotics_jog_joint",
                {
                    "joint": "shoulder_pan",
                    "direction": "positive",
                    "expected_revision": 999999,
                },
            )
            assert stale.isError, stale
            report["checks"].append({"stale_revision_rejected": True})
            stopped = await invoke("robotics_control_stop", {})
            assert stopped["stopped"]
            report["checks"].append(stopped)
            report["final_state"] = await invoke("robotics_joint_state", {})
    destination = ROOT / "runs/mcp-joint-verification.json"
    destination.write_text(json.dumps(report, indent=2))
    print(f"Verified {len(report['checks'])} MCP checks. {destination}")


if __name__ == "__main__":
    asyncio.run(main())
