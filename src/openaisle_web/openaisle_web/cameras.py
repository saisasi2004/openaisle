"""Live robot camera frames for the operations dashboard.

Subscribes to each GooseBot's simulated camera topics over Gazebo transport and keeps the latest frame,
JPEG-encoding it on request. Nothing is synthesised: without the simulator (or its Python bindings) the
feeds report as unavailable, and a feed without a recent frame reports its age.
"""

from __future__ import annotations

import threading
import time

FEEDS = {
    "front": ("Front camera", "/{robot}/front_camera/image"),
    "wrist": ("Wrist RGB-D camera", "/{robot}/wrist_camera/image"),
}


class CameraHub:
    def __init__(self, robots: list[str]):
        self.robots = list(robots)
        self._lock = threading.Lock()
        self._frames: dict[tuple[str, str], tuple[float, int, int, bytes]] = {}
        self._jpeg: dict[tuple[str, str], tuple[float, bytes]] = {}
        self._node = None
        self._error: str | None = None
        self._started = False

    def _start(self) -> None:
        with self._lock:
            if self._started:
                return
            self._started = True
        try:
            from gz.msgs10.image_pb2 import Image  # noqa: PLC0415
            from gz.transport13 import Node  # noqa: PLC0415
        except ImportError as error:
            self._error = f"Gazebo transport Python bindings unavailable ({error.name})"
            return
        self._node = Node()
        for robot in self.robots:
            for feed, (_, pattern) in FEEDS.items():
                topic = pattern.format(robot=robot)
                if not self._node.subscribe(Image, topic, lambda msg, key=(robot, feed): self._on_image(key, msg)):
                    self._error = f"could not subscribe to {topic}"

    def _on_image(self, key: tuple[str, str], msg) -> None:
        if msg.pixel_format_type != 3:  # RGB_INT8, as configured for both cameras
            return
        with self._lock:
            self._frames[key] = (time.monotonic(), msg.width, msg.height, bytes(msg.data))

    def status(self) -> dict:
        self._start()
        now = time.monotonic()
        with self._lock:
            frames = dict(self._frames)
        robots = []
        for robot in self.robots:
            feeds = []
            for feed, (label, pattern) in FEEDS.items():
                frame = frames.get((robot, feed))
                feeds.append({"feed": feed, "label": label, "topic": pattern.format(robot=robot),
                              "age_s": round(now - frame[0], 2) if frame else None,
                              "size": [frame[1], frame[2]] if frame else None})
            robots.append({"robot_id": robot, "feeds": feeds})
        return {"available": self._error is None, "reason": self._error, "robots": robots}

    def jpeg(self, robot: str, feed: str, quality: int = 75) -> tuple[bytes, float] | None:
        """Latest frame as JPEG and its age in seconds, or None if no frame has arrived."""
        if robot not in self.robots or feed not in FEEDS:
            raise KeyError(f"camera {robot}/{feed}")
        self._start()
        key = (robot, feed)
        with self._lock:
            frame = self._frames.get(key)
            cached = self._jpeg.get(key)
        if frame is None:
            return None
        stamp, width, height, data = frame
        if cached is None or cached[0] != stamp:
            import cv2  # noqa: PLC0415
            import numpy as np  # noqa: PLC0415

            rgb = np.frombuffer(data, np.uint8).reshape(height, width, 3)
            ok, encoded = cv2.imencode(".jpg", cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR),
                                       [cv2.IMWRITE_JPEG_QUALITY, quality])
            if not ok:
                return None
            cached = (stamp, encoded.tobytes())
            with self._lock:
                self._jpeg[key] = cached
        return cached[1], time.monotonic() - stamp
