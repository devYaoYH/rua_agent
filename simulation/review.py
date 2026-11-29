"""Render a synchronized overview and wrist film from the accepted physics trace."""

import html
import math
import imageio_ffmpeg
import subprocess

import cv2
import numpy as np
from PIL import Image, ImageDraw

from application.contracts import (
    MARKER_ERROR_PX,
    POSE_FRAME_SKEW_S,
    PATH_RAD,
    START_RAD,
    TOOL_M,
    drift_bounds,
    save,
)
from application.geometry import intrinsics
from simulation.agent_rollout import mj, Rejected

W, H, FPS = 480, 320, 10


def calibrate_wrist(model, data, optics):
    """Install the measured tool-to-camera transform; render an ideal lens then warp to RGB."""
    if optics is None:
        return
    camera = model.camera("arm_wrist")
    body = model.cam_bodyid[camera.id]
    tool = data.site("arm_gripper_frame")
    world_rot = (
        tool.xmat.reshape(3, 3)
        @ cv2.Rodrigues(np.array(optics.camera_to_tool_rotvec))[0]
    )
    camera.pos[:] = data.xmat[body].reshape(3, 3).T @ (
        tool.xpos + tool.xmat.reshape(3, 3) @ optics.camera_in_tool_m - data.xpos[body]
    )
    local_rot = data.xmat[body].reshape(3, 3).T @ world_rot @ np.diag([1.0, -1.0, -1.0])
    mj.mju_mat2Quat(camera.quat, local_rot.ravel())
    w, h = optics.image_size
    # Cover the calibrated image after inverse distortion, including off-axis lenses.
    grid = np.stack(
        np.meshgrid(np.linspace(0, w - 1, 24), np.linspace(0, h - 1, 24)), axis=-1
    )
    rays = cv2.undistortPoints(
        grid.reshape(-1, 1, 2), intrinsics(optics), np.array(optics.distortion)
    ).reshape(-1, 2)
    slopes = np.max(np.abs(rays), axis=0)
    camera.fovy[0] = np.degrees(2 * np.arctan(1.02 * max(slopes[1], slopes[0] * H / W)))
    mj.mj_forward(model, data)


def wrist_map(optics, focal):
    u, v = np.meshgrid(np.arange(W), np.arange(H))
    w, h = optics.image_size
    raw = np.stack(((u + 0.5) * w / W - 0.5, (v + 0.5) * h / H - 0.5), axis=-1)
    ideal = cv2.undistortPoints(
        raw.reshape(-1, 1, 2), intrinsics(optics), np.array(optics.distortion)
    ).reshape(H, W, 2)
    return (ideal * focal + [(W - 1) / 2, (H - 1) / 2]).astype(np.float32)


def landmarks(scene, survey):
    points = {}
    for box in scene.obstacles:
        x, y, z = box.size_m
        c, s = np.cos(box.yaw_rad), np.sin(box.yaw_rad)
        for label, offset in (
            (("rim", (x / 2, y / 2, z / 2)),)
            if box.kind == "open_tray"
            else (("top", (0, 0, z / 2)),)
        ):
            dx, dy, dz = offset
            points[f"{box.name}.{label}"] = np.asarray(box.center_m) + [
                c * dx - s * dy,
                s * dx + c * dy,
                dz,
            ]
    if survey and survey.wrist:
        for marker in survey.wrist.markers:
            for i, corner in enumerate(marker.corners_m):
                points[f"{marker.attached_to}.tag{marker.id}.{i}"] = np.asarray(corner)
    return points


def locate(xyz, model, data, focal, optics):
    camera = data.camera("arm_wrist")
    local = (xyz - camera.xpos) @ camera.xmat.reshape(3, 3) * [1, -1, -1]
    result = {"world_m": list(xyz), "pixel": None, "visibility": "behind"}
    near = model.vis.map.znear * model.stat.extent
    if local[2] <= near:
        return result
    ideal = local[:2] / local[2] * focal + [(W - 1) / 2, (H - 1) / 2]
    uv = ideal
    if optics:
        raw = cv2.projectPoints(
            local.reshape(1, 3),
            np.zeros(3),
            np.zeros(3),
            intrinsics(optics),
            np.array(optics.distortion),
        )[0].ravel()
        result["sensor_pixel"] = raw.tolist()
        uv = (raw + 0.5) * np.array([W, H]) / optics.image_size - 0.5
    result["pixel"] = uv.tolist()
    result["visibility"] = "outside"
    if all(0 <= u < n for u, n in zip(uv, (W, H))) and all(
        0 <= u < n for u, n in zip(ideal, (W, H))
    ):
        ray = xyz - camera.xpos
        distance = np.linalg.norm(ray)
        direction = ray / distance
        clipped = near * distance / local[2]
        hit = mj.mj_ray(
            model,
            data,
            camera.xpos + clipped * direction,
            direction,
            mj.MjvOption().geomgroup,
            True,
            -1,
            None,
        )
        result["visibility"] = (
            "occluded" if 0 <= hit < distance - clipped - 0.001 else "visible"
        )
    return result


def scene_preview(out, prepared, scene=None):
    if scene is None:
        from application.contracts import Reconstruction

        scene = Reconstruction.model_validate_json((out / "scene.json").read_bytes())
    model, data, *_ = prepared
    view = mj.MjvCamera()
    view.lookat[:] = [0.15, 0, 0.12]
    view.distance = 0.90
    with mj.Renderer(model, H, W) as renderer:
        sheet = Image.new(
            "RGB", (2 * W, H + 24 * math.ceil(len(scene.obstacles) / 4)), "#11202b"
        )
        for i, (azimuth, elevation) in enumerate(((40, -30), (70, -78))):
            view.azimuth, view.elevation = azimuth, elevation
            renderer.update_scene(data, camera=view)
            sheet.paste(Image.fromarray(renderer.render()), (i * W, 0))
        draw = ImageDraw.Draw(sheet)
        for i, obj in enumerate(scene.obstacles):
            geom_name = f"object_{i}_{'floor' if obj.kind == 'open_tray' else 'solid'}"
            # Older snapshots only contain a padded collision geom.
            gid = mj.mj_name2id(model, mj.mjtObj.mjOBJ_GEOM, geom_name)
            color = (
                tuple((255 * model.geom_rgba[gid, :3]).astype(int))
                if gid >= 0
                else (51, 140, 204)
            )
            x, y = 10 + (i % 4) * W // 2, H + (i // 4) * 24 + 5
            draw.rectangle((x, y + 1, x + 11, y + 12), fill=color)
            draw.text((x + 17, y), obj.name, fill="white")
        sheet.save(out / "scene.jpg", quality=90)


def render_review(out, prepared, scene, capture, route, paths, survey, goal):
    model, initial, qids, _, _ = prepared
    data = mj.MjData(model)
    mj.mj_copyData(data, model, initial)
    cam = model.camera("arm_wrist")
    focal = H / (2 * math.tan(math.radians(cam.fovy[0]) / 2))
    optics = survey.wrist if survey else None
    warp = wrist_map(optics, focal) if optics else None
    fixed = landmarks(scene, survey)
    view = mj.MjvCamera()
    view.lookat[:] = [0.15, 0, 0.12]
    view.distance, view.azimuth, view.elevation = 0.78, 130, -26
    boundaries = np.cumsum([0] + [p[-1]["t"] for p in paths])
    timing = []
    encoder = imageio_ffmpeg.get_ffmpeg_exe()
    with mj.Renderer(model, H, W) as renderer:
        cmd = [
            encoder,
            "-nostdin",
            "-loglevel",
            "error",
            "-y",
            "-f",
            "rawvideo",
            "-pix_fmt",
            "rgb24",
            "-s",
            f"{2 * W}x{H + 60}",
            "-r",
            str(FPS),
            "-i",
            "pipe:0",
            "-c:v",
            "libx264",
            "-pix_fmt",
            "yuv420p",
            "-movflags",
            "+faststart",
            str(out / "trajectory.mp4"),
        ]
        with subprocess.Popen(cmd, stdin=subprocess.PIPE) as process:
            try:
                for frame in range(math.ceil(boundaries[-1] * FPS) + 1):
                    t = min(frame / FPS, boundaries[-1])
                    step = min(
                        np.searchsorted(boundaries[1:], t, side="right"), len(paths) - 1
                    )
                    path = paths[step]
                    st = t - boundaries[step]
                    times = [r["t"] for r in path]
                    i = min(max(1, np.searchsorted(times, st)), len(path) - 1)
                    a, b = path[i - 1 : i + 1]
                    alpha = np.clip((st - a["t"]) / (b["t"] - a["t"]), 0, 1)
                    q = (1 - alpha) * np.asarray(a["q"]) + alpha * np.asarray(b["q"])
                    if "state_qpos" in a:
                        data.qpos[:] = (1 - alpha) * np.asarray(
                            a["state_qpos"]
                        ) + alpha * np.asarray(b["state_qpos"])
                        mj.mj_normalizeQuat(model, data.qpos)
                    data.qpos[qids] = q
                    data.joint("arm_gripper").qpos[0] = (1 - alpha) * a[
                        "jaw_rad"
                    ] + alpha * b["jaw_rad"]
                    mj.mj_forward(model, data)
                    renderer.update_scene(data, camera=view)
                    canvas = Image.new("RGB", (W * 2, H + 60), "#11202b")
                    canvas.paste(Image.fromarray(renderer.render()), (0, 0))
                    renderer.update_scene(data, camera="arm_wrist")
                    rgb = renderer.render()
                    if warp is not None:
                        rgb = cv2.remap(rgb, warp, None, cv2.INTER_LINEAR)
                    wrist = Image.fromarray(rgb)
                    points = {
                        **fixed,
                        f"goal {step + 1}": np.asarray(route.targets_m[step]),
                    }
                    if "state_qpos" in a:
                        points["litter_scoop.top"] = data.body(
                            "demo_litter_scoop_litter_scoop"
                        ).xpos.copy()
                    observations = {
                        name: locate(xyz, model, data, focal, optics)
                        for name, xyz in points.items()
                    }
                    draw = ImageDraw.Draw(wrist)
                    for name, obs in observations.items():
                        if (
                            optics
                            and capture.source == "station"
                            and ".tag" in name
                            and obs["visibility"] != "visible"
                        ):
                            raise Rejected(
                                f"{name} {obs['visibility']} in planned wrist image, move {step + 1} at {st:.2f} s"
                            )
                        if obs["visibility"] == "visible" or (
                            name.startswith("goal ") and obs["visibility"] == "occluded"
                        ):
                            x, y = obs["pixel"]
                            color = (
                                "yellow" if obs["visibility"] == "visible" else "orange"
                            )
                            if color == "orange":
                                name += " (occluded)"
                            draw.ellipse(
                                (x - 3, y - 3, x + 3, y + 3), outline=color, width=2
                            )
                            draw.text(
                                (max(2, min(x + 5, W - 85)), max(0, y - 12)),
                                name,
                                fill="yellow",
                                stroke_width=1,
                                stroke_fill="black",
                            )
                    canvas.paste(wrist, (W, 0))
                    draw = ImageDraw.Draw(canvas)
                    draw.text(
                        (10, H + 6),
                        f"Overview | {t:.2f} s | {path[-1].get('stage', f'Move {step + 1} of {len(paths)}')}",
                        fill="white",
                    )
                    draw.text(
                        (W + 10, H + 6),
                        f"Wrist camera    |    {'calibrated' if optics else 'nominal optics'}",
                        fill="white",
                    )
                    hidden = [
                        name
                        for name, obs in observations.items()
                        if obs["visibility"] != "visible"
                    ]
                    draw.text(
                        (10, H + 32),
                        "Outside view or occluded: "
                        + (", ".join(hidden)[:115] or "none"),
                        fill="white",
                    )
                    process.stdin.write(canvas.tobytes())
                    timing.append(
                        {
                            "frame": frame,
                            "time_s": float(t),
                            "move": int(step + 1),
                            "joints_rad": q.tolist(),
                            "tool_m": data.site("arm_gripper_frame").xpos.tolist(),
                            "landmarks": observations,
                        }
                    )
            finally:
                process.stdin.close()
            if process.wait():
                raise RuntimeError("ffmpeg failed to encode trajectory")
    checkpoints = [
        {
            "move": i,
            "stage": path[-1].get("stage", "Reach"),
            "time_s": float(boundaries[i]),
            "target_m": target,
            "q_rad": path[-1]["q"],
            "tool_m": path[-1]["xyz"],
            "joint_tolerance_rad": START_RAD,
            "tool_tolerance_m": TOOL_M,
        }
        for i, (target, path) in enumerate(zip(route.targets_m, paths, strict=True), 1)
    ]
    save(
        out / "waypoints.json",
        {
            "bounds": drift_bounds(),
            "wrist_limits": {
                "corner_residual_px": MARKER_ERROR_PX,
                "frame_pose_skew_s": POSE_FRAME_SKEW_S,
            },
            "wrist_image_size": [W, H],
            "optics": "calibrated" if optics else "nominal",
            "checkpoints": checkpoints,
            "frames": timing,
        },
    )
    rows = "".join(
        f"<tr><td>{c['move']}</td><td>{c['time_s']:.2f}</td><td>{', '.join(format(v * 1000, '.1f') for v in c['tool_m'])}</td></tr>"
        for c in checkpoints
    )
    issues = "".join(f"<li>{html.escape(note)}</li>" for note in scene.uncertainties)
    (
        out / "review.html"
    ).write_text(f"""<!doctype html><html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width"><title>SO-101 rehearsal</title>
<style>body{{font:16px system-ui;max-width:960px;margin:32px auto;padding:0 16px;color:#182c39}}img,video{{width:100%}}td,th{{padding:6px 16px;text-align:left}}a{{color:#145b76}}</style>
<h1>{html.escape(goal)}</h1><p>Scene from {html.escape(capture.source)} capture. Wrist optics: {"measured" if optics else "nominal"}.</p>
<h2>Reconstructed scene</h2><img src="scene.jpg" alt="MuJoCo scene from two angles"><p><a href="scene.mjb">3D model</a> · <a href="scene.json">Geometry estimates</a> · <a href="photo.jpg">Source photo</a>{' · <a href="overview.jpg">Overview photo</a>' if (out / "overview.jpg").exists() else ""}</p><ul>{issues}</ul>
<h2>Planned movement</h2><video src="trajectory.mp4" controls preload="metadata"></video>
<h2>Settled waypoints</h2><table><tr><th>Move</th><th>Time (s)</th><th>Simulated tool XYZ (mm)</th></tr>{rows}</table>
<p>Path tolerance {PATH_RAD} rad · settled joint tolerance {START_RAD} rad · tool tolerance {TOOL_M * 1000:.0f} mm.</p>
<a href="waypoints.json">Frame-by-frame landmark predictions and bounds</a> · <a href="sequence.json">RUA action sequence</a></html>""")
