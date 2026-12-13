"""Telemetry persistence used by the ROS 2 collector node.

The node feeds occupancy grids and robot poses (already transformed into the
shared map frame at observation time) into :class:`TelemetryCollector`, which
throttles pose samples per robot, versions maps and writes in batches.
"""

from __future__ import annotations

from math import isclose
import sqlite3
import threading
import zlib

from openaisle_orchestrator.database import transaction, utc_now


class TelemetryCollector:
    def __init__(self, conn: sqlite3.Connection, *, pose_sample_hz: float = 2.0, batch_size: int = 200):
        self.conn = conn
        self.period = 1.0 / pose_sample_hz
        self.batch_size = batch_size
        self._poses: list[tuple] = []
        self._last_sample: dict[tuple[str, str], float] = {}
        self._maps: dict[str, dict] = {}
        self._lock = threading.Lock()

    def map_update(self, *, run_id: str, frame_id: str, resolution: float, width: int, height: int, origin_x: float,
                   origin_y: float, origin_yaw: float, data: bytes, t: float, source: str = "SLAM") -> str:
        """Store a grid and return its map version.

        A grid that only grows by whole cells around the same aligned origin
        keeps its version (SLAM expanding the map). A change of resolution,
        orientation, frame or cell alignment, or of run, starts a new version.
        """
        current = self._maps.get(run_id)
        same = current is not None and current["frame_id"] == frame_id and isclose(current["resolution"], resolution) \
            and isclose(current["origin_yaw"], origin_yaw, abs_tol=1e-6) \
            and _aligned(origin_x - current["origin_x"], resolution) and _aligned(origin_y - current["origin_y"], resolution) \
            and current["source"] == source
        with transaction(self.conn):
            if not same:
                count = self.conn.execute("SELECT COUNT(*) FROM map_versions WHERE run_id = ?", (run_id,)).fetchone()[0]
                version = f"{run_id}-map{count + 1}"
                self.conn.execute(
                    "INSERT INTO map_versions (map_version, run_id, source, frame_id, resolution, width, height, "
                    "origin_x, origin_y, origin_yaw, data, first_seen_t, updated_t) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, "
                    "?, ?, ?, ?)", (version, run_id, source, frame_id, resolution, width, height, origin_x, origin_y,
                                    origin_yaw, zlib.compress(data), t, t))
                self.conn.execute("UPDATE system_state SET map_version = ? WHERE id = 1", (version,))
            else:
                version = current["map_version"]
                self.conn.execute("UPDATE map_versions SET width = ?, height = ?, origin_x = ?, origin_y = ?, "
                                  "data = ?, updated_t = ? WHERE map_version = ?",
                                  (width, height, origin_x, origin_y, zlib.compress(data), t, version))
        self._maps[run_id] = {"map_version": version, "frame_id": frame_id, "resolution": resolution,
                              "origin_x": origin_x, "origin_y": origin_y, "origin_yaw": origin_yaw, "source": source}
        return version

    def current_map(self, run_id: str) -> str | None:
        entry = self._maps.get(run_id)
        return entry["map_version"] if entry else None

    def pose(self, *, run_id: str, map_version: str | None, robot_id: str, t: float, x: float | None,
             y: float | None, yaw: float | None, valid: bool, state: str | None) -> bool:
        """Buffer a pose sample if the robot's sampling period has elapsed."""
        key = (run_id, robot_id)
        last = self._last_sample.get(key)
        if last is not None and t - last < self.period - 1e-9 and t >= last:
            return False
        self._last_sample[key] = t
        with self._lock:
            self._poses.append((run_id, map_version, robot_id, t, x, y, yaw, int(bool(valid)), state))
            full = len(self._poses) >= self.batch_size
        if full:
            self.flush()
        return True

    def flush(self) -> int:
        with self._lock:
            rows, self._poses = self._poses, []
        if rows:
            with transaction(self.conn):
                self.conn.executemany("INSERT OR IGNORE INTO pose_samples (run_id, map_version, robot_id, t, x, y, yaw, "
                                      "valid, state) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?)", rows)
        return len(rows)

    def apply_retention(self, days: int) -> int:
        """Delete raw pose samples of runs that ended more than ``days`` ago."""
        with transaction(self.conn):
            cursor = self.conn.execute(
                "DELETE FROM pose_samples WHERE run_id IN (SELECT run_id FROM runs WHERE ended_at IS NOT NULL AND "
                "julianday(?) - julianday(ended_at) > ?)", (utc_now(), days))
        return cursor.rowcount


def _aligned(offset: float, resolution: float) -> bool:
    cells = offset / resolution
    return abs(cells - round(cells)) < 1e-3
