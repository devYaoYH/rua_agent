"""Exercise the shared tool boundary with a synthetic capture and supplied route."""

import json
from pathlib import Path

from robotics_tools.catalog import call


async def checked(name, arguments):
    response = await call(name, arguments)
    if not response["ok"]:
        raise RuntimeError(f"{name}: {response['error']}")
    return response["result"]


async def run():
    capture = await checked("robotics_capture", {"source": "fixture"})
    directory = Path(capture["directory"])
    scene = json.loads((directory / "fixture-scene.json").read_bytes())
    state = json.loads((directory / "capture.json").read_bytes())
    environment = await checked(
        "robotics_build_environment",
        {"episode_id": capture["episode_id"], "scene": scene},
    )
    x, y, z = state["tool_m"]
    submission = await checked(
        "robotics_simulate",
        {
            "episode_id": environment["episode_id"],
            "goal": "Move the tool 25 mm left at the same height",
            "route": {
                "reachable": True,
                "reason": "Synthetic lateral reach",
                "targets_m": [[x, y + 0.025, z]],
            },
        },
    )
    inspected = await checked(
        "robotics_inspect", {"episode_id": submission["episode_id"]}
    )
    refused = await call("robotics_preflight", {"episode_id": submission["episode_id"]})
    if refused["ok"] or "physical" not in refused["error"]["message"].lower():
        raise RuntimeError(
            f"Expected synthetic submission to fail physical preflight: {refused}"
        )
    from robotics_tools import tracing

    return {
        "trace": tracing.report(),
        "submission": submission["episode_id"],
        "review": submission["files"]["review.html"],
        "moves": inspected["moves"],
        "synthetic_hardware_preflight": "refused as expected",
    }
