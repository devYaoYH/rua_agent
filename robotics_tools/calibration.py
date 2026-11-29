"""Load the accepted physical wrist calibration without copying machine data into code."""

import importlib.util
import os
from pathlib import Path

import cv2
import numpy as np

from application.contracts import ROOT, Optics, calibration


def load():
    path = (
        Path(
            os.environ.get(
                "RUA_WRIST_CALIBRATION",
                str(ROOT / "hardware/local/so101-wrist/.robot_calibration.json"),
            )
        )
        .expanduser()
        .resolve()
    )
    helper = (
        ROOT
        / "vendor/robotics-antigravity-plugin/plugins/robotics/skills/workspace-calibration/scripts/calibration.py"
    )
    spec = importlib.util.spec_from_file_location("workspace_calibration", helper)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    value = module.load_calibration(path)
    if (
        value.get("environment") != "physical"
        or value.get("validation", {}).get("accepted") is not True
    ):
        raise ValueError(f"Accepted physical wrist calibration required: {path}")
    serial, version = calibration()
    identity = value["robot_identity"]
    if (
        identity["robot"] != f"so101-{serial}"
        or identity["setup_calibration_sha256"] != version
    ):
        raise ValueError("Wrist calibration does not match the selected robot setup")
    k = np.asarray(value["K"], dtype=float)
    t = np.asarray(value["T_ee_cam"], dtype=float)
    if (
        k.shape != (3, 3)
        or t.shape != (4, 4)
        or not np.isfinite(k).all()
        or not np.isfinite(t).all()
    ):
        raise ValueError("Invalid wrist calibration matrices")
    r = t[:3, :3]
    if (
        not np.allclose(r.T @ r, np.eye(3), atol=1e-6)
        or not np.isclose(np.linalg.det(r), 1)
        or not np.allclose(t[3], [0, 0, 0, 1])
    ):
        raise ValueError("Invalid camera-to-tool rigid transform")
    optics = Optics(
        image_size=value["image_size"],
        focal_px=[k[0, 0], k[1, 1]],
        principal_px=[k[0, 2], k[1, 2]],
        distortion=value["D"],
    ).model_dump(mode="json")
    optics.update(
        camera_in_tool_m=t[:3, 3].tolist(),
        camera_to_tool_rotvec=cv2.Rodrigues(r)[0].ravel().tolist(),
    )
    return {
        "path": str(path),
        "camera": value["camera"],
        "environment": "physical",
        "robot_identity": identity,
        "frames": value["frames"],
        "K": value["K"],
        "D": value["D"],
        "T_ee_cam": value["T_ee_cam"],
        "optics": optics,
        "validation": value["validation"]["report"],
        "workspace_survey_required": True,
    }


def check_image(profile, jpeg):
    pixels = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
    if pixels is None or list(pixels.shape[1::-1]) != profile["optics"]["image_size"]:
        raise ValueError("Wrist image resolution does not match the saved calibration")


def check_capture(profile, capture):
    identity = profile["robot_identity"]
    if (
        capture.robot != identity["robot"]
        or capture.calibration_sha256 != identity["setup_calibration_sha256"]
        or capture.station_configuration != identity["station_configuration"]
    ):
        raise ValueError("Capture station does not match the wrist calibration")
