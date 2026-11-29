"""Calibrated OpenCV geometry shared by stereo reconstruction and live wrist checks."""

import cv2
import numpy as np


def intrinsics(optics):
    fx, fy = optics.focal_px
    cx, cy = optics.principal_px
    return np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1.0]])


def wrist_pose(position, quaternion, optics):
    x, y, z, w = quaternion
    cross = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    rotation = np.eye(3) + 2 * w * cross + 2 * cross @ cross
    return (
        position + rotation @ optics.camera_in_tool_m,
        rotation @ cv2.Rodrigues(np.array(optics.camera_to_tool_rotvec))[0],
    )


def markers(jpeg, optics):
    gray = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_GRAYSCALE)
    if gray is None or gray.shape[::-1] != optics.image_size:
        raise ValueError("Camera calibration resolution mismatch")
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    corners, ids, _ = cv2.aruco.ArucoDetector(dictionary).detectMarkers(gray)
    if ids is None or len(set(ids.flatten())) != len(ids):
        raise ValueError("Missing or ambiguous landmarks")
    return {int(i): c.reshape(4, 2) for i, c in zip(ids.flatten(), corners)}


def triangulate(corners, optics, poses):
    projections, observations = [], []
    for uv, camera, (origin, rotation) in zip(corners, optics, poses, strict=True):
        normalized = cv2.undistortPoints(
            np.asarray(uv, dtype=float).reshape(-1, 1, 2),
            intrinsics(camera),
            np.array(camera.distortion),
        ).reshape(-1, 2)
        observations.append(normalized.T)
        projections.append(np.column_stack((rotation.T, -rotation.T @ origin)))
    homogeneous = cv2.triangulatePoints(*projections, *observations)
    if np.min(abs(homogeneous[3])) < 1e-9:
        raise ValueError("Stereo depth is indeterminate")
    points = (homogeneous[:3] / homogeneous[3]).T
    rays = [points - origin for origin, _ in poses]
    cosine = np.sum(rays[0] * rays[1], axis=1) / np.prod(
        [np.linalg.norm(r, axis=1) for r in rays], axis=0
    )
    if not np.isfinite(points).all() or np.any(abs(cosine) > np.cos(np.deg2rad(4))):
        raise ValueError("Insufficient stereo parallax")
    for uv, camera, (origin, rotation) in zip(corners, optics, poses, strict=True):
        local = (points - origin) @ rotation
        if np.min(local[:, 2]) <= 0:
            raise ValueError("Landmark behind camera")
        fitted = cv2.projectPoints(
            local,
            np.zeros(3),
            np.zeros(3),
            intrinsics(camera),
            np.array(camera.distortion),
        )[0].reshape(-1, 2)
        if np.max(np.linalg.norm(fitted - uv, axis=1)) > 3:
            raise ValueError("Stereo reprojection error above 3 px")
    return points


def fuse(scene, capture, survey, primary, overview):
    cameras = [survey.wrist, survey.overview]
    found = [markers(jpg, cam) for jpg, cam in zip([primary, overview], cameras)]
    poses = [
        wrist_pose(capture.tool_m, capture.tool_quaternion, survey.wrist),
        (
            np.asarray(survey.overview.camera_in_base_m),
            cv2.Rodrigues(np.asarray(survey.overview.camera_to_base_rotvec))[0],
        ),
    ]
    offsets, evidence = {}, {}
    for marker in survey.wrist.markers:
        if any(marker.id not in detected for detected in found):
            raise ValueError(f"Stereo pair missing marker {marker.id}")
        points = triangulate([f[marker.id] for f in found], cameras, poses)
        evidence[str(marker.id)] = points.tolist()
        offsets.setdefault(marker.attached_to, []).extend(points - marker.corners_m)
    for name, shifts in offsets.items():
        if np.max(np.linalg.norm(shifts - np.mean(shifts, axis=0), axis=1)) > 0.005:
            scene.uncertainties.append(
                f"{name}: measured orientation differs from survey"
            )
    if np.max(np.linalg.norm(offsets["table"], axis=1)) > 0.005:
        scene.uncertainties.append("Table registration differs from survey")
    measured = {box.name: box for box in survey.obstacles}
    for box in scene.obstacles:
        if box.name in offsets and box.name in measured:
            box.center_m = tuple(
                measured[box.name].center_m + np.mean(offsets[box.name], axis=0)
            )
    return evidence
