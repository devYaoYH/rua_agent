"""Local, timestamped camera evidence and deterministic replay of the visual checks."""

import json
from pathlib import Path
import numpy as np
from types import SimpleNamespace

from application.contracts import POSE_FRAME_SKEW_S
from hardware.vision import check_markers, check_waypoint_pixels, image_change


def record(directory, step, stamp, arm, jpeg):
    frames = directory / "hardware-frames"
    frames.mkdir(exist_ok=True)
    name = f"{step}-{round(stamp * 1e9)}.jpg"
    (frames / name).write_bytes(jpeg)
    row = {
        "step": step,
        "captured_s": stamp,
        "sampled_s": int(arm.sampled_unix_nano.root) / 1e9,
        "file": name,
        "joints": arm.measured_joints,
        "tool_m": arm.tool.position,
        "quaternion": arm.tool.quaternion,
    }
    with (directory / "hardware-frames.jsonl").open("a") as stream:
        stream.write(json.dumps(row, allow_nan=False) + "\n")


def audit(directory, survey, paths, baseline, waypoints=None):
    from hardware.execute import on_path

    if not survey:
        raise ValueError("A recorded physical episode and camera survey are required")
    log = directory / "hardware-frames.jsonl"
    if not log.is_file():
        raise ValueError("No hardware frames were recorded")
    count = cursor = previous_step = 0
    last_stamp = 0.0
    findings = []
    frames = waypoints["frames"] if waypoints and survey.mount == "wrist" else []
    times = [f["time_s"] for f in frames]
    starts = np.cumsum([0.0] + [p[-1, 0] for p in paths])
    for line in log.read_text().splitlines():
        row = json.loads(line)
        step, stamp = row["step"], row["captured_s"]
        count += 1
        try:
            if not 1 <= step <= len(paths) or step < previous_step:
                raise ValueError("Invalid recorded move index")
            if step != previous_step:
                cursor = 0
            elapsed = stamp - last_stamp if step == previous_step else 0.5
            if not np.isfinite(
                [
                    stamp,
                    row["sampled_s"],
                    *row["tool_m"],
                    *row["joints"],
                    *row["quaternion"],
                ]
            ).all():
                raise ValueError("Non-finite sample")
            if stamp <= last_stamp:
                raise ValueError("Non-increasing frame timestamp")
            if abs(stamp - row["sampled_s"]) > (
                POSE_FRAME_SKEW_S if survey.mount == "wrist" else 0.5
            ):
                raise ValueError("Frame and arm sample time differ")
            pose = SimpleNamespace(position=row["tool_m"], quaternion=row["quaternion"])
            arm = SimpleNamespace(tool=pose, measured_joints=row["joints"])
            cursor = on_path(arm, paths[step - 1], cursor, elapsed)
            if Path(row["file"]).name != row["file"]:
                raise ValueError("Invalid frame name")
            frame = (directory / "hardware-frames" / row["file"]).read_bytes()
            if survey.mount == "wrist":
                found = check_markers(frame, arm, survey.wrist)
                if frames:
                    check_waypoint_pixels(
                        found,
                        survey.wrist,
                        frames,
                        times,
                        starts[step - 1] + paths[step - 1][cursor, 0],
                    )
            else:
                image_change(baseline, frame, survey.watch_roi)
        except (ValueError, OSError) as exc:
            findings.append({"step": step, "frame": row["file"], "detail": str(exc)})
        last_stamp, previous_step = stamp, step
    if not count:
        raise ValueError("Empty frame recording")
    return {
        "checked_frames": count,
        "violations": findings,
        "completed_moves": sum(
            (directory / f"hardware-step-{i + 1}.json").is_file()
            for i in range(len(paths))
        ),
        "planned_moves": len(paths),
    }
