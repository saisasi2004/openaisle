"""RGB-D analysis of one shelf slot or bin, located from its ArUco marker.

The slot frame is derived from the marker pose: u runs into the shelf from
the marker plane, v across the slot from its left edge, and h up from the
shelf surface. Depth pixels are back-projected, expressed in that frame and
kept if they fall inside the slot volume. Points standing above the shelf
surface are object evidence; the rest is shelf, back panel or dividers.
Evidence is grouped into items across the slot; the slot is OCCUPIED when at
least one compact, item-sized group stands above the shelf, EMPTY when almost
nothing does, and UNCERTAIN otherwise.

Depth sensing tells an empty slot from an occupied one. It does not count
occluded items, so the result is a classification with a confidence, the
visible front objects and the free facing positions in the front row.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


FRONT_BAND_M = 0.06  # front margin of stocked items plus a tolerance for the slot frame


@dataclass(frozen=True)
class SlotGeometry:
    width_m: float
    depth_m: float
    clear_height_m: float
    marker_below_shelf_m: float = 0.055  # marker centre below the shelf surface
    surface_margin_m: float = 0.012      # ignore points this close to the shelf surface
    edge_margin_m: float = 0.015


def backproject(depth: np.ndarray, camera_matrix: np.ndarray, stride: int = 2) -> np.ndarray:
    """Nx3 camera-frame points from a depth image in metres (NaN/0 ignored)."""
    fx, fy, cx, cy = camera_matrix[0, 0], camera_matrix[1, 1], camera_matrix[0, 2], camera_matrix[1, 2]
    rows, cols = np.mgrid[0:depth.shape[0]:stride, 0:depth.shape[1]:stride]
    z = depth[rows, cols].astype(np.float64)
    valid = np.isfinite(z) & (z > 0)
    x = (cols[valid] - cx) * z[valid] / fx
    y = (rows[valid] - cy) * z[valid] / fy
    return np.column_stack([x, y, z[valid]])


def to_slot_frame(points_camera: np.ndarray, camera_from_marker: np.ndarray, geometry: SlotGeometry) -> np.ndarray:
    """Express camera points as (u into shelf, v from left edge, h above surface)."""
    marker_from_camera = np.linalg.inv(camera_from_marker)
    homogeneous = np.column_stack([points_camera, np.ones(len(points_camera))])
    m = (marker_from_camera @ homogeneous.T).T[:, :3]
    return np.column_stack([-m[:, 2], m[:, 0] + geometry.width_m / 2, m[:, 1] - geometry.marker_below_shelf_m])


def analyse(depth: np.ndarray, camera_matrix: np.ndarray, camera_from_marker: np.ndarray, geometry: SlotGeometry, *,
            item_width_m: float | None = None, capacity: int | None = None, facing_gap_m: float = 0.02,
            min_points: int = 150, item_depth_m: float | None = None) -> dict:
    points = to_slot_frame(backproject(depth, camera_matrix), camera_from_marker, geometry)
    g = geometry
    inside = ((points[:, 0] > 0.0) & (points[:, 0] < g.depth_m - g.edge_margin_m)
              & (points[:, 1] > g.edge_margin_m) & (points[:, 1] < g.width_m - g.edge_margin_m)
              & (points[:, 2] > -0.02) & (points[:, 2] < g.clear_height_m))
    region = points[inside]
    if len(region) < min_points:
        return {"classification": "SENSOR_FAILURE" if len(region) < min_points // 5 else "UNCERTAIN",
                "confidence": 0.0, "objects": [], "free_positions": None, "points": int(len(region))}
    objects_mask = region[:, 2] > g.surface_margin_m
    # Points on the back panel are not objects even though they stand above the surface.
    objects_mask &= region[:, 0] < g.depth_m - 2 * g.edge_margin_m
    front_mask = objects_mask
    if item_depth_m:
        # Stock stands in one front row: items are found in the band one product deep from the opening,
        # so shelf surface or back-panel points further in cannot bridge the gaps between items.
        front_mask = objects_mask & (region[:, 0] < FRONT_BAND_M + item_depth_m)
    ratio = float(objects_mask.mean())
    # An item is a compact cluster of points standing clearly above the shelf; scattered noise is not.
    objects = [obj for obj in cluster_objects(region[front_mask])
               if obj["height"] >= 0.03 and obj["width"] >= 0.02 and obj["points"] >= 60]
    if objects:
        evidence = sum(obj["points"] for obj in objects)
        classification, confidence = "OCCUPIED", min(0.99, 0.7 + 0.29 * min(1.0, evidence / 400))
    elif ratio < 0.02:
        classification, confidence = "EMPTY", min(0.99, 0.6 + 0.4 * (0.02 - ratio) / 0.02 * min(1.0, len(region) / 2000))
    else:
        classification, confidence = "UNCERTAIN", 0.4
    free = None
    if item_width_m and capacity:
        free = free_positions(objects, g.width_m, item_width_m, capacity, facing_gap_m)
    return {"classification": classification, "confidence": round(confidence, 3), "objects": objects,
            "free_positions": free, "points": int(len(region)), "object_ratio": round(ratio, 4)}


def cluster_objects(points: np.ndarray, gap_m: float = 0.012, min_points: int = 30) -> list[dict]:
    """Group object points into items by gaps across the slot width."""
    if len(points) == 0:
        return []
    order = np.argsort(points[:, 1])
    sorted_points = points[order]
    splits = np.where(np.diff(sorted_points[:, 1]) > gap_m)[0] + 1
    clusters = []
    for group in np.split(sorted_points, splits):
        if len(group) < min_points:
            continue
        front = float(np.percentile(group[:, 0], 5))
        clusters.append({"front_u": round(front, 4), "center_v": round(float(group[:, 1].mean()), 4),
                         "width": round(float(np.ptp(group[:, 1])), 4), "height": round(float(group[:, 2].max()), 4),
                         "points": int(len(group))})
    return clusters


def free_positions(objects: list[dict], slot_width: float, item_width: float, capacity: int, gap: float) -> int:
    """Front-row facing positions not overlapped by any visible object."""
    pitch = item_width + gap
    free = 0
    for index in range(capacity):
        centre = slot_width / 2 + (index - (capacity - 1) / 2) * pitch
        lo, hi = centre - item_width / 2, centre + item_width / 2
        if not any(obj["center_v"] + obj["width"] / 2 > lo and obj["center_v"] - obj["width"] / 2 < hi
                   for obj in objects):
            free += 1
    return free
