"""Frontier detection on an occupancy grid (pure Python + NumPy).

A frontier cell is free (0 <= value < 50) and 4-adjacent to unknown (-1).
Frontier cells are grouped into 8-connected clusters; clusters smaller than
``min_cells`` are ignored. Centroids are returned in the map frame using the
grid's origin, orientation and resolution.
"""

from __future__ import annotations

from collections import deque
from math import cos, sin

import numpy as np


def frontier_mask(grid: np.ndarray) -> np.ndarray:
    free = (grid >= 0) & (grid < 50)
    unknown = grid < 0
    near_unknown = np.zeros_like(unknown)
    near_unknown[1:, :] |= unknown[:-1, :]
    near_unknown[:-1, :] |= unknown[1:, :]
    near_unknown[:, 1:] |= unknown[:, :-1]
    near_unknown[:, :-1] |= unknown[:, 1:]
    return free & near_unknown


def frontier_clusters(grid: np.ndarray, resolution: float, origin: tuple[float, float, float], *,
                      min_cells: int = 8) -> list[dict]:
    mask = frontier_mask(grid)
    seen = np.zeros_like(mask)
    clusters = []
    ox, oy, yaw = origin
    c, s = cos(yaw), sin(yaw)
    for row, col in zip(*np.nonzero(mask)):
        if seen[row, col]:
            continue
        cells, queue = [], deque([(row, col)])
        seen[row, col] = True
        while queue:
            r, q = queue.popleft()
            cells.append((r, q))
            for dr in (-1, 0, 1):
                for dq in (-1, 0, 1):
                    nr, nq = r + dr, q + dq
                    if 0 <= nr < mask.shape[0] and 0 <= nq < mask.shape[1] and mask[nr, nq] and not seen[nr, nq]:
                        seen[nr, nq] = True
                        queue.append((nr, nq))
        if len(cells) < min_cells:
            continue
        rows, cols = np.array(cells).T
        gx, gy = (cols.mean() + 0.5) * resolution, (rows.mean() + 0.5) * resolution
        clusters.append({"x": ox + c * gx - s * gy, "y": oy + s * gx + c * gy, "cells": len(cells),
                         "size_m": len(cells) * resolution})
    return sorted(clusters, key=lambda item: -item["cells"])


def explored_area(grid: np.ndarray, resolution: float) -> float:
    return float(np.count_nonzero(grid >= 0) * resolution * resolution)
