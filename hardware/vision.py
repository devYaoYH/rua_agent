"""Camera checks for a fixed workspace view or surveyed markers on a moving wrist."""

import io

import cv2
import numpy as np
from PIL import Image

from application.contracts import CAMERA_CHANGE

MARKER_ERROR_PX = 6.0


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
    gray = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_GRAYSCALE)
    if gray is None or gray.shape[::-1] != optics.image_size:
        raise ValueError("Wrist camera calibration resolution mismatch")
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    corners, ids, _ = cv2.aruco.ArucoDetector(dictionary).detectMarkers(gray)
    if ids is None or len(set(ids.flatten())) != len(ids):
        raise ValueError("Missing or ambiguous wrist landmarks")
    found = dict(zip(ids.flatten(), corners))
    x, y, z, w = arm.tool.quaternion
    # Local camera axes are OpenCV +X right, +Y down, +Z forward.
    cross = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    world_tool = np.eye(3) + 2 * w * cross + 2 * cross @ cross
    world_cam = world_tool @ cv2.Rodrigues(np.array(optics.camera_to_tool_rotvec))[0]
    cam_pos = arm.tool.position + world_tool @ optics.camera_in_tool_m
    fx, fy = optics.focal_px
    cx, cy = optics.principal_px
    k = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1.0]])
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
