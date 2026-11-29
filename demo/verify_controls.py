"""Verify the running web controls and hosted agent's MCP handoff, in simulation."""

import argparse
import asyncio
import json
import time
from urllib.error import HTTPError
from urllib.request import Request, urlopen

from application.contracts import ROOT

URL = "http://127.0.0.1:8787"


def request(path, body=None):
    data = json.dumps(body).encode() if body is not None else None
    value = Request(URL + path, data=data, headers={"Content-Type": "application/json"})
    try:
        with urlopen(value, timeout=30) as response:
            return response.status, response.read()
    except HTTPError as exc:
        return exc.code, exc.read()


async def main(hosted=False):
    checks = []

    async def read(path):
        code, body = await asyncio.to_thread(request, path)
        assert code == 200, (code, body)
        return json.loads(body)

    async def control(tool, arguments):
        code, body = await asyncio.to_thread(request, "/api/control", {"tool": tool, "arguments": arguments})
        return code, json.loads(body)

    state = await read("/api/state")
    assert state["mcp_connected"] and not state["busy"], state["status"]
    assert (await read("/api/control/state"))["result"]["mode"] == "holding"
    code, refused = await control("robotics_jog_joint", {"target": "hardware", "joint": "shoulder_pan", "direction": "positive"})
    assert code == 409 and "simulation" in refused["error"]
    checks.append({"hardware_target_rejected": True})

    for camera in ("overview", "wrist"):
        code, data = await asyncio.to_thread(request, f"/api/control/camera/{camera}")
        assert code == 200 and data[:2] == b"\xff\xd8", (code, data[:400])
        checks.append({"live_camera": camera, "bytes": len(data)})

    moving = asyncio.create_task(control("robotics_jog_joint", {"joint": "shoulder_pan", "direction": "positive", "degrees": 20, "max_joint_speed": .1}))
    for _ in range(30):
        await asyncio.sleep(.05)
        if (await read("/api/control/state"))["result"]["mode"] == "moving":
            break
    else:
        raise AssertionError("Expected an in-progress simulation movement")
    code, busy = await control("robotics_set_gripper", {"opening": .5})
    assert code == 409, busy
    checks.append({"overlapping_command_rejected": True})
    started = time.perf_counter()
    code, stopped = await control("robotics_control_stop", {})
    assert code == 200 and stopped["result"]["stopped"], stopped
    seconds = time.perf_counter() - started
    assert seconds < 3, seconds
    _, interrupted = await asyncio.wait_for(moving, timeout=5)
    assert not interrupted["ok"] or not interrupted["result"]["completed"], interrupted
    assert (await read("/api/control/state"))["result"]["mode"] == "holding"
    checks.append({"stop_preempted_movement": True, "confirmation_s": seconds, "movement": interrupted})

    if hosted:
        before = await read("/api/state")
        offset = len(before["events"])
        code, _ = await asyncio.to_thread(request, "/api/chat", {"message": "Use the live RUA MCP tools to read the current joint state and capture the live overview camera. Do not move the arm or plan a trajectory. Briefly confirm the five joint and gripper controls available in the manual panel."})
        assert code == 202
        deadline = time.monotonic() + 240
        while time.monotonic() < deadline:
            after = await read("/api/state")
            if not after["busy"]:
                break
            await asyncio.sleep(2)
        else:
            raise AssertionError("Hosted agent did not finish within 240 seconds")
        assert after["status"] == "ready", after["messages"][-1]
        called = {item.get("name") for item in after["events"][offset:] if item["kind"] == "tool_completed" and item["ok"]}
        assert {"robotics_joint_state", "robotics_control_camera"} <= called, called
        checks.append({"hosted_agent_mcp_tools": sorted(called), "reply": after["messages"][-1]["text"]})

    output = ROOT / "runs/manual-control-verification.json"
    output.write_text(json.dumps({"url": URL, "target": "simulation", "checks": checks}, indent=2))
    print(f"Verified {len(checks)} web-control checks. {output}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--hosted", action="store_true")
    asyncio.run(main(parser.parse_args().hosted))
