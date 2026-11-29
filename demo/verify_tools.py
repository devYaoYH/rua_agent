"""Check pickup, simulated execution, drift stop and recovery through the shared tools."""

import asyncio
import json

from robotics_tools.catalog import call
from application.contracts import ROOT


async def checked(name, arguments):
    response = await call(name, arguments)
    if not response["ok"]:
        raise RuntimeError(f"{name}: {response['error']}")
    return response["result"]


async def environment(capture_id):
    scene = json.loads((ROOT / "runs" / capture_id / "fixture-scene.json").read_bytes())
    return await checked(
        "robotics_build_environment", {"episode_id": capture_id, "scene": scene}
    )


async def main():
    capture = await checked("robotics_capture", {"source": "mock"})
    env = await environment(capture["episode_id"])
    pickup = await checked(
        "robotics_plan_pickup",
        {
            "episode_id": env["episode_id"],
            "goal": "Pick up the scoop and hold it 80 mm above the table",
            "lift_height_m": 0.08,
        },
    )
    await checked("robotics_inspect", {"episode_id": pickup["episode_id"]})
    run = await checked("robotics_mock_execute", {"episode_id": pickup["episode_id"]})
    assert run["outcome"] == "completed"
    print("Pickup completed", pickup["measurement"]["object_lift_m"], flush=True)
    env = await environment(run["next_capture_id"])
    feedback = json.loads(
        (ROOT / "runs" / run["next_capture_id"] / "capture.json").read_bytes()
    )
    x, y, z = feedback["tool_m"]
    target = [x, y + 0.02, z]
    route = {
        "reachable": True,
        "reason": "Left reach while holding the scoop",
        "targets_m": [target],
    }
    reach = await checked(
        "robotics_simulate",
        {"episode_id": env["episode_id"], "goal": "Move 20 mm left", "route": route},
    )
    await checked("robotics_inspect", {"episode_id": reach["episode_id"]})
    stop = await checked(
        "robotics_mock_execute",
        {"episode_id": reach["episode_id"], "inject_drift": True},
    )
    assert stop["outcome"] == "drift_stop" and stop["replan_required"]
    print("Drift stopped replay", stop["checked_samples"], flush=True)
    env = await environment(stop["next_capture_id"])
    recovery = await checked(
        "robotics_simulate",
        {
            "episode_id": env["episode_id"],
            "goal": "Finish the original 20 mm left reach",
            "route": route,
        },
    )
    await checked("robotics_inspect", {"episode_id": recovery["episode_id"]})
    report = {
        "pickup": pickup["episode_id"],
        "measurement": pickup["measurement"],
        "execution": run,
        "drift": stop,
        "replacement": recovery["episode_id"],
    }
    path = ROOT / "runs" / "demo-tool-verification.json"
    path.write_text(json.dumps(report, indent=2))
    print("Recovery verified", recovery["episode_id"], flush=True)


if __name__ == "__main__":
    asyncio.run(main())
