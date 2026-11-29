"""Camera checks for a fixed workspace view or surveyed markers on a moving wrist."""

import io

import cv2
import numpy as np
from PIL import Image

from application.contracts import CAMERA_CHANGE, MARKER_ERROR_PX
from application.geometry import markers, wrist_pose, intrinsics


def image_change(reference, current, roi):
    def tiles(jpeg):
        image = Image.open(io.BytesIO(jpeg)).convert("RGB")
        w, h = image.size
        bounds = tuple(round(v * d) for v, d in zip(roi, (w, h, w, h)))
        pixels = np.asarray(
            image.crop(bounds).resize((64, 64), Image.Resampling.BOX), dtype=float
        )
        return image.size, pixels

    size, baseline = tiles(reference)
    now_size, now = tiles(current)
    if size != now_size:
        raise ValueError("Camera resolution changed")
    # Maximum local mean over 8x8 tiles; localized changes survive background averaging.
    change = (
        np.abs(now - baseline).reshape(8, 8, 8, 8, 3).mean(axis=(1, 3, 4)).max() / 255
    )
    if change > CAMERA_CHANGE:
        raise ValueError(f"Scene image drift: tile difference {change:.3f}")


def check_markers(jpeg, arm, optics):
    found = markers(jpeg, optics)
    cam_pos, world_cam = wrist_pose(arm.tool.position, arm.tool.quaternion, optics)
    k = intrinsics(optics)
    for marker in optics.markers:
        if marker.id not in found:
            raise ValueError(f"Lost wrist marker {marker.id}")
        camera_points = (np.asarray(marker.corners_m) - cam_pos) @ world_cam
        if min(camera_points[:, 2]) <= 0:
            raise ValueError("Surveyed marker behind camera")
        pixels = cv2.projectPoints(
            camera_points, np.zeros(3), np.zeros(3), k, np.array(optics.distortion)
        )[0].reshape(4, 2)
        errors = np.linalg.norm(pixels - found[marker.id].reshape(4, 2), axis=1)
        if max(errors) > MARKER_ERROR_PX:
            raise ValueError(f"Marker {marker.id} drift: {max(errors):.1f} pixels")
    return found


def check_waypoint_pixels(found, optics, frames, times, progress):
    """Interpolate the film's calibrated projections at the matched trace position."""
    index = int(np.clip(np.searchsorted(times, progress), 1, len(times) - 1))
    a, b = frames[index - 1 : index + 1]
    span = b["time_s"] - a["time_s"]
    alpha = np.clip((progress - a["time_s"]) / span, 0, 1)
    for tag in optics.markers:
        for corner in range(4):
            name = f"{tag.attached_to}.tag{tag.id}.{corner}"
            first, last = (frame["landmarks"][name] for frame in (a, b))
            if first["visibility"] != "visible" or last["visibility"] != "visible":
                raise ValueError(f"No visible wrist reference for {name}")
            expected = (1 - alpha) * np.asarray(
                first["sensor_pixel"]
            ) + alpha * np.asarray(last["sensor_pixel"])
            error = np.linalg.norm(found[tag.id][corner] - expected)
            if error > MARKER_ERROR_PX:
                raise ValueError(
                    f"{name} differs from planned wrist view by {error:.1f} px"
                )
