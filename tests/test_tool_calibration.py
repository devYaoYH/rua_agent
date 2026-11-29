"""Physical profile binding and image compatibility, without hardware motion."""

import json
import os
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import cv2
import numpy as np
from robotics_tools.calibration import load, check_image, check_capture
from types import SimpleNamespace


class CalibrationTests(unittest.TestCase):
    def test_identity_acceptance_and_resolution(self):
        profile = {
            "environment": "physical",
            "camera": "usb:0",
            "frames": {},
            "validation": {"accepted": True, "report": {}},
            "robot_identity": {
                "robot": "so101-test",
                "setup_calibration_sha256": "version",
                "station_configuration": "station",
            },
            "K": [[700, 0, 640], [0, 700, 360], [0, 0, 1]],
            "D": [0] * 5,
            "T_ee_cam": np.eye(4).tolist(),
            "image_size": [1280, 720],
        }
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "calibration.json"
            with (
                patch.dict(os.environ, RUA_WRIST_CALIBRATION=str(path)),
                patch(
                    "robotics_tools.calibration.calibration",
                    return_value=("test", "version"),
                ),
            ):
                path.write_text(json.dumps(profile))
                result = load()
                self.assertEqual(result["optics"]["focal_px"], [700, 700])
                jpeg = cv2.imencode(".jpg", np.zeros((720, 1280, 3), np.uint8))[
                    1
                ].tobytes()
                check_image(result, jpeg)
                with self.assertRaises(ValueError):
                    check_image(
                        result,
                        cv2.imencode(".jpg", np.zeros((480, 640, 3), np.uint8))[
                            1
                        ].tobytes(),
                    )
                capture = SimpleNamespace(
                    robot="so101-test",
                    calibration_sha256="version",
                    station_configuration="wrong",
                )
                with self.assertRaises(ValueError):
                    check_capture(result, capture)
                for key, value in [
                    ("environment", "simulation"),
                    ("validation", {"accepted": False}),
                    ("robot_identity", {**profile["robot_identity"], "robot": "other"}),
                ]:
                    path.write_text(json.dumps({**profile, key: value}))
                    with self.assertRaises(ValueError):
                        load()
