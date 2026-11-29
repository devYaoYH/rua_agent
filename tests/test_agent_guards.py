import asyncio
import io
import time
import unittest
from types import SimpleNamespace
from unittest.mock import AsyncMock, patch

import cv2
import numpy as np
from PIL import Image

from application.capture import fresh
from application.contracts import WristOptics
from hardware.execute import on_path, watched_move
from hardware.vision import check_markers, image_change


def jpeg(image):
    output = io.BytesIO()
    Image.fromarray(image).save(output, format="JPEG")
    return output.getvalue()


class DriftChecks(unittest.TestCase):
    def test_stale_and_future_stamps(self):
        for offset in (-3, 2):
            with self.assertRaises(ValueError):
                fresh(int((time.time() + offset) * 1e9), 0.5)

    def test_tile_drift(self):
        base = np.zeros((128, 128, 3), np.uint8)
        changed = base.copy()
        changed[32:48, 32:48] = 255
        image_change(jpeg(base), jpeg(base), (0, 0, 1, 1))
        with self.assertRaisesRegex(ValueError, "Scene image drift"):
            image_change(jpeg(base), jpeg(changed), (0, 0, 1, 1))

    def test_wrist_landmark(self):
        board = np.full((200, 200), 255, np.uint8)
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        board[60:140, 60:140] = cv2.aruco.generateImageMarker(dictionary, 7, 80)
        optics = WristOptics(
            image_size=(200, 200),
            focal_px=(200, 200),
            principal_px=(100, 100),
            distortion=(0,) * 5,
            camera_in_tool_m=(0, 0, 0),
            camera_to_tool_rotvec=(0, 0, 0),
            markers=[
                dict(
                    id=7,
                    attached_to="table",
                    corners_m=[
                        (-0.2, -0.2, 1),
                        (0.195, -0.2, 1),
                        (0.195, 0.195, 1),
                        (-0.2, 0.195, 1),
                    ],
                )
            ],
        )
        arm = SimpleNamespace(
            tool=SimpleNamespace(position=[0, 0, 0], quaternion=[0, 0, 0, 1])
        )
        check_markers(jpeg(board), arm, optics)
        arm.tool.position = [0.05, 0, 0]
        with self.assertRaisesRegex(ValueError, "drift"):
            check_markers(jpeg(board), arm, optics)
        with self.assertRaisesRegex(ValueError, "landmarks"):
            check_markers(jpeg(np.zeros_like(board)), arm, optics)

    def test_joint_and_tool_corridor(self):
        path = np.zeros((3, 9))
        path[:, 0] = [0, 0.04, 0.08]
        arm = SimpleNamespace(
            measured_joints=[0] * 5, tool=SimpleNamespace(position=[0, 0, 0])
        )
        self.assertEqual(on_path(arm, path, 1, 0.03), 1)
        arm.tool.position = [0.014, 0, 0]
        with self.assertRaisesRegex(ValueError, "corridor"):
            on_path(arm, path, 0, 0.03)


class MotionStop(unittest.IsolatedAsyncioTestCase):
    async def test_stops_on_feedback_loss_or_drift(self):
        for failure in [
            TimeoutError(),
            ValueError("joint drift"),
            asyncio.CancelledError(),
        ]:
            stop = AsyncMock(return_value=SimpleNamespace(completed=True))
            station = SimpleNamespace(arm=lambda _: SimpleNamespace(stop=stop))
            lease = SimpleNamespace(start_compiled_execution=AsyncMock())
            path = np.zeros((2, 9))
            with (
                patch("hardware.execute.feedback", AsyncMock(side_effect=failure)),
                patch("hardware.execute.visual", AsyncMock(return_value=time.time())),
            ):
                with self.assertRaises(type(failure)):
                    await watched_move(
                        station, lease, "compiled", None, None, b"", path, 0
                    )
            stop.assert_awaited_once()


if __name__ == "__main__":
    unittest.main()
