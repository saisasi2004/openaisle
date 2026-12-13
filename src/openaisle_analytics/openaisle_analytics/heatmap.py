"""Traffic heatmaps aligned with a recorded occupancy grid (specification 18.2).

Bins are square cells in the occupancy grid's own frame: a map-frame point p
maps to grid coordinates R(-origin_yaw) * (p - origin), so rotated map origins
line up with the rendered grid image. Only pose samples recorded against the
requested map version are used; traces from other maps are never overlaid.

Modes:
* ``dwell``   seconds spent per cell, weighted by elapsed time between samples
* ``traversal`` number of entries into each cell
* ``waiting`` dwell restricted to samples taken while the robot was WAITING
* ``pick_frequency`` successful picks at registered shelf locations

A pair of samples contributes only if both are valid, the gap is at most
``max_pose_gap_s`` and the implied speed is physically possible; gaps and
teleports are never bridged. Robot-traffic modes mask cells whose centre is
occupied or unknown in the grid.
"""

from __future__ import annotations

import base64
from math import ceil, cos, floor, hypot, sin
import sqlite3
import zlib

MODES = {"dwell": "s", "traversal": "entries", "waiting": "s", "pick_frequency": "picks"}
OCCUPIED = 65


class HeatmapError(ValueError):
    """No usable map for the request (as opposed to an invalid parameter)."""


def map_row(conn: sqlite3.Connection, run_id: str, map_version: str | None = None) -> sqlite3.Row | None:
    if map_version:
        return conn.execute("SELECT * FROM map_versions WHERE map_version = ? AND run_id = ?",
                            (map_version, run_id)).fetchone()
    return conn.execute("SELECT * FROM map_versions WHERE run_id = ? ORDER BY updated_t DESC, rowid DESC LIMIT 1",
                        (run_id,)).fetchone()


def grid_values(row: sqlite3.Row) -> bytes:
    return zlib.decompress(row["data"]) if row["data"] else b""


def map_payload(row: sqlite3.Row) -> dict:
    """Map metadata plus base64 occupancy (int8, row-major from the origin corner)."""
    return {"map_version": row["map_version"], "source": row["source"], "frame_id": row["frame_id"],
            "resolution": row["resolution"], "width": row["width"], "height": row["height"],
            "origin": {"x": row["origin_x"], "y": row["origin_y"], "yaw": row["origin_yaw"]},
            "updated_t": row["updated_t"], "data_b64": base64.b64encode(grid_values(row)).decode("ascii")}


class GridFrame:
    def __init__(self, row: sqlite3.Row, cell_size: float):
        if cell_size < row["resolution"]:
            raise ValueError(f"cell size {cell_size} m is finer than the map resolution {row['resolution']} m")
        self.res = row["resolution"]
        self.width, self.height = row["width"], row["height"]
        self.ox, self.oy, self.yaw = row["origin_x"], row["origin_y"], row["origin_yaw"]
        self.cell = cell_size
        self.cols = max(1, ceil(self.width * self.res / cell_size))
        self.rows = max(1, ceil(self.height * self.res / cell_size))
        raw = grid_values(row)
        self.grid = [value - 256 if value > 127 else value for value in raw] if raw else []
        self._c, self._s = cos(-self.yaw), sin(-self.yaw)

    def cell_of(self, x: float, y: float) -> tuple[int, int] | None:
        dx, dy = x - self.ox, y - self.oy
        gx = self._c * dx - self._s * dy
        gy = self._s * dx + self._c * dy
        i, j = floor(gx / self.cell), floor(gy / self.cell)
        return (i, j) if 0 <= i < self.cols and 0 <= j < self.rows else None

    def masked(self, i: int, j: int) -> bool:
        if not self.grid:
            return False
        col = min(self.width - 1, int(((i + 0.5) * self.cell) / self.res))
        row = min(self.height - 1, int(((j + 0.5) * self.cell) / self.res))
        value = self.grid[row * self.width + col]
        return value < 0 or value >= OCCUPIED

    def centre(self, i: int, j: int) -> tuple[float, float]:
        gx, gy = (i + 0.5) * self.cell, (j + 0.5) * self.cell
        c, s = cos(self.yaw), sin(self.yaw)
        return self.ox + c * gx - s * gy, self.oy + s * gx + c * gy


def heatmap(conn: sqlite3.Connection, *, run_id: str, map_version: str | None = None, mode: str = "dwell",
            cell_size: float = 0.25, robot_id: str | None = None, t_from: float | None = None,
            t_to: float | None = None, max_pose_gap_s: float = 2.0, max_speed_mps: float = 1.5,
            scale_max: float | None = None) -> dict:
    if mode not in MODES:
        raise ValueError(f"mode must be one of {sorted(MODES)}")
    row = map_row(conn, run_id, map_version)
    if row is None:
        raise HeatmapError("no occupancy grid has been recorded for this run" if not map_version
                           else f"map version {map_version} does not belong to run {run_id}")
    frame = GridFrame(row, cell_size)
    values: dict[tuple[int, int], float] = {}
    excluded = {"invalid": 0, "gap": 0, "teleport": 0, "outside_map": 0, "masked": 0}
    unregistered = 0

    if mode == "pick_frequency":
        unregistered = _pick_frequency(conn, frame, row, run_id, robot_id, t_from, t_to, values)
    else:
        query = "SELECT robot_id, t, x, y, valid, state FROM pose_samples WHERE run_id = ? AND map_version = ?"
        args: list = [run_id, row["map_version"]]
        if robot_id:
            query += " AND robot_id = ?"
            args.append(robot_id)
        if t_from is not None:
            query += " AND t >= ?"
            args.append(t_from)
        if t_to is not None:
            query += " AND t <= ?"
            args.append(t_to)
        samples: dict[str, list] = {}
        for sample in conn.execute(query + " ORDER BY robot_id, t", args):
            samples.setdefault(sample["robot_id"], []).append(sample)
        for points in samples.values():
            previous_cell = None
            for index, sample in enumerate(points):
                if not sample["valid"]:
                    excluded["invalid"] += 1
                    previous_cell = None
                    continue
                here = frame.cell_of(sample["x"], sample["y"])
                if here is None:
                    excluded["outside_map"] += 1
                    previous_cell = None
                    continue
                nxt = points[index + 1] if index + 1 < len(points) else None
                linked = False
                if nxt is not None and nxt["valid"]:
                    dt = nxt["t"] - sample["t"]
                    distance = hypot(nxt["x"] - sample["x"], nxt["y"] - sample["y"])
                    if dt <= 0 or dt > max_pose_gap_s:
                        excluded["gap"] += 1
                    elif distance > max_speed_mps * dt + 0.05:
                        excluded["teleport"] += 1
                    else:
                        linked = True
                if mode == "traversal":
                    if here != previous_cell:
                        values[here] = values.get(here, 0) + 1
                    previous_cell = here if linked else None
                elif linked and (mode == "dwell" or sample["state"] == "WAITING"):
                    values[here] = values.get(here, 0) + (nxt["t"] - sample["t"])
        for key in [key for key in values if frame.masked(*key)]:
            excluded["masked"] += 1
            del values[key]

    peak = max(values.values(), default=0.0)
    scale = scale_max if scale_max and scale_max > 0 else peak
    cells = [[i, j, round(value, 4)] for (i, j), value in sorted(values.items())]
    return {
        "run_id": run_id, "map_version": row["map_version"], "mode": mode, "units": MODES[mode],
        "cell_size_m": cell_size, "cols": frame.cols, "rows": frame.rows,
        "grid": {"resolution": frame.res, "width": frame.width, "height": frame.height,
                 "origin": {"x": frame.ox, "y": frame.oy, "yaw": frame.yaw}},
        "cells": cells, "max_value": round(peak, 4), "scale_max": round(scale, 4),
        "normalization": "fixed" if scale_max else "max", "total": round(sum(values.values()), 4),
        "excluded": excluded, "unregistered_pick_locations": unregistered,
        "filters": {"robot_id": robot_id, "t_from": t_from, "t_to": t_to},
    }


def _pick_frequency(conn, frame: GridFrame, row, run_id, robot_id, t_from, t_to, values) -> int:
    """Count successful shelf picks at registered marker positions."""
    query = ("SELECT e.location_id, m.map_x, m.map_y, m.approved, m.source, m.plan_x, m.plan_y "
             "FROM telemetry_events e JOIN storage_locations l ON l.location_id = e.location_id "
             "LEFT JOIN shelf_markers m ON m.aruco_id = l.marker_id "
             "WHERE e.run_id = ? AND e.event_type = 'GRASP_ATTEMPT' AND e.outcome = 'SUCCESS' "
             "AND l.location_type = 'SHELF_SLOT'")
    args: list = [run_id]
    for clause, value in (("e.robot_id = ?", robot_id), ("e.t >= ?", t_from), ("e.t <= ?", t_to)):
        if value is not None:
            query += f" AND {clause}"
            args.append(value)
    unregistered = 0
    for pick in conn.execute(query, args):
        if pick["source"] == "OBSERVED" and pick["approved"]:
            x, y = pick["map_x"], pick["map_y"]
        elif row["source"] == "PLAN":
            x, y = pick["plan_x"], pick["plan_y"]  # the plan map shares the plan frame
        else:
            unregistered += 1
            continue
        cell = frame.cell_of(x, y)
        if cell is not None:
            values[cell] = values.get(cell, 0) + 1
    return unregistered
