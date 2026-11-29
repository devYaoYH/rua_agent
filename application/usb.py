"""Continuously drain an explicitly selected local USB camera and timestamp fresh frames."""

import asyncio
import atexit
import threading
import time

import cv2

_sources = {}


class Camera:
    def __init__(self, device):
        self.device = device
        self.latest = None
        self.error = None
        self.closed = threading.Event()
        self.thread = threading.Thread(target=self.read, daemon=True)
        self.thread.start()
        atexit.register(self.close)

    def read(self):
        capture = cv2.VideoCapture(self.device)
        try:
            if not capture.isOpened():
                raise ValueError(f"Cannot open USB camera {self.device}")
            capture.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            warmup = 4
            while not self.closed.is_set():
                ok, pixels = capture.read()
                stamp = time.time()
                if not ok:
                    raise ValueError("USB camera stopped delivering frames")
                if warmup:
                    warmup -= 1
                    continue
                ok, encoded = cv2.imencode(".jpg", pixels)
                if not ok:
                    raise ValueError("USB JPEG encoding failed")
                self.latest = encoded.tobytes(), stamp
        except Exception as exc:
            self.error = exc
        finally:
            capture.release()

    def close(self):
        self.closed.set()
        self.thread.join(timeout=1)


async def snapshot(name):
    index = name.removeprefix("usb:")
    if not index.isdecimal():
        raise ValueError("Use usb:<device index> for a local camera")
    if name not in _sources:
        _sources[name] = Camera(int(index))
    camera = _sources[name]
    requested = time.time()
    async with asyncio.timeout(5):
        while True:
            if camera.error:
                del _sources[name]
                raise ValueError(str(camera.error))
            frame = camera.latest
            if frame and frame[1] >= requested:
                return frame
            await asyncio.sleep(0.01)
