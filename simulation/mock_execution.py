"""Replay accepted simulated observations through the shared drift guards."""

import json
import time
from types import SimpleNamespace

import numpy as np

from application.contracts import save
from hardware.execute import load_bundle, on_path, near
from application.contracts import START_RAD
from robotics_tools.operations import episode_path, new_episode
from simulation.agent_rollout import mj, initialize
from simulation.mock_scene import save_capture


def replay(params):
    directory = episode_path(params.episode_id)
    pickup = (directory / "mock-submission.json").is_file()
    if pickup:
        from simulation.mock_pickup import load_pickup

        capture, scene, _, _, paths = load_pickup(directory)
    else:
        capture, scene, _, _, paths, *_ = load_bundle(directory)
    full_rows = json.loads((directory / "trace.json").read_bytes())
    if capture.source != "fixture" or not (directory / "mock-scene.mjb").is_file():
        raise ValueError("Mock execution requires the mesh-based simulation fixture")
    with (directory / "mock-execution-started.json").open("x") as marker:
        json.dump({"time": time.time(), "inject_drift": params.inject_drift}, marker)
    model = mj.MjModel.from_binary_path(str(directory / "scene.mjb"))
    _, data, qids, *_ = initialize(model, mj.MjData(model), capture)
    observation_log = []
    stopped = None
    completed = 0
    total = sum(len(path) for path in paths)
    observed = 0
    for step, path in enumerate(paths, 1):
        cursor = 0
        for sample_index, sample in enumerate(path):
            observed += 1
            tool = sample[6:].copy()
            joints = sample[1:6].copy()
            injected = params.inject_drift and observed >= total // 2
            if injected:
                tool[0] += 0.03
            arm = SimpleNamespace(
                measured_joints=joints, tool=SimpleNamespace(position=tool)
            )
            try:
                cursor = on_path(arm, path, cursor, 0.04)
            except ValueError as exc:
                stopped = {
                    "move": step,
                    "reference_time_s": float(sample[0]),
                    "reason": str(exc),
                    "tool_offset_m": 0.03,
                }
            observation_log.append(
                {
                    "move": step,
                    "t": float(sample[0]),
                    "joints_rad": joints.tolist(),
                    "tool_m": tool.tolist(),
                    "within_bounds": stopped is None,
                }
            )
            if stopped:
                break
            row = full_rows[step - 1][sample_index]
            if "state_qpos" in row:
                data.qpos[:] = row["state_qpos"]
                if pickup:
                    data.eq_active[model.equality("demo_grasp").id] = row.get("stage") in {
                        "Verify mock grasp",
                        "Lift scoop",
                        "Hold and verify",
                    }
            data.qpos[qids] = joints
            mj.mj_forward(model, data)
        if stopped:
            break
        near(arm, path[-1, 1:6], path[-1, 6:], START_RAD)
        completed += 1
    quat = np.empty(4)
    mj.mju_mat2Quat(quat, data.site("arm_gripper_frame").xmat)
    fresh = capture.model_copy(
        update={
            "captured_s": time.time(),
            "jaw": float(data.joint("arm_gripper").qpos[0]) / 1.5,
            "joints": tuple(data.qpos[qids]),
            "tool_m": tuple(data.site("arm_gripper_frame").xpos),
            "tool_quaternion": (*quat[1:], quat[0]),
        }
    )
    recovery = new_episode("mock-feedback")
    save_capture(recovery, model, data, fresh, scene)
    targets = json.loads((directory / "route.json").read_bytes())["targets_m"]
    result = {
        "mode": "simulated feedback replay",
        "outcome": "drift_stop" if stopped else "completed",
        "completed_moves": completed,
        "total_moves": len(paths),
        "checked_samples": observed,
        "stop": stopped,
        "next_capture_id": recovery.name,
        "remaining_targets_m": targets[completed:],
        "replan_required": stopped is not None,
        "feedback_path": str(directory / "mock-feedback.json"),
        "capture_files": {
            name: str(recovery / name)
            for name in ("photo.jpg", "overview.jpg", "capture.json")
        },
    }
    save(
        directory / "mock-feedback.json",
        {"summary": result, "samples": observation_log},
    )
    return result
