"""Grasp and placement geometry for the fixed angled dual-tool wrist.

All poses are 4x4 transforms in the robot base frame. A TCP frame has +z
along the approach direction (out of the tool) and, for the jaw, +y along the
finger travel. MoveIt receives the corresponding tool0 (flange) pose,
computed from the selected TCP's fixed offset, so both tools share one
planning group.
"""

from __future__ import annotations

import numpy as np

TCP_LINKS = {"MECHANICAL_GRIP": "mechanical_tcp", "PNEUMATIC_SUCTION": "suction_tcp"}


def frame(approach, lateral, position) -> np.ndarray:
    z = np.asarray(approach, dtype=float)
    z /= np.linalg.norm(z)
    y = np.asarray(lateral, dtype=float)
    y = y - np.dot(y, z) * z
    y /= np.linalg.norm(y)
    x = np.cross(y, z)
    matrix = np.eye(4)
    matrix[:3, 0], matrix[:3, 1], matrix[:3, 2], matrix[:3, 3] = x, y, z, position
    return matrix


def shelf_grasp(object_front, inward, tool: str, item_depth: float, *, pre_distance: float = 0.12,
                lift: float = 0.015, retreat: float = 0.18) -> dict[str, np.ndarray]:
    """Approach horizontally through the slot opening towards an item's front face.

    ``object_front`` is the centre of the item's front face, ``inward`` the
    horizontal direction into the shelf. The jaw closes across the slot width
    around the item's centre; the suction cups touch the front face.
    """
    inward = np.asarray(inward, dtype=float)
    inward[2] = 0.0
    inward /= np.linalg.norm(inward)
    across = np.cross([0.0, 0.0, 1.0], inward)
    front = np.asarray(object_front, dtype=float)
    contact = front + inward * (item_depth / 2 if tool == "MECHANICAL_GRIP" else 0.004)
    grasp = frame(inward, across, contact)
    pre = frame(inward, across, contact - inward * pre_distance)
    lifted = frame(inward, across, contact + np.array([0, 0, lift]))
    out = frame(inward, across, contact + np.array([0, 0, lift]) - inward * retreat)
    return {"pre_grasp": pre, "grasp": grasp, "lift": lifted, "retreat": out}


def top_down(target, heading=(1.0, 0.0, 0.0), *, height: float = 0.0) -> np.ndarray:
    """TCP pointing straight down above ``target`` (tote compartments, bins)."""
    position = np.asarray(target, dtype=float) + np.array([0.0, 0.0, height])
    return frame([0.0, 0.0, -1.0], heading, position)


def tote_place(slot_floor, rim_height: float, release_above_rim: float, item_height: float) -> dict[str, np.ndarray]:
    """Approach and release poses above a compartment; the item bottom clears the rim."""
    floor = np.asarray(slot_floor, dtype=float)
    release_z = max(rim_height + release_above_rim, floor[2] + item_height + 0.02)
    release = top_down([floor[0], floor[1], release_z])
    approach = top_down([floor[0], floor[1], release_z + 0.12])
    return {"approach": approach, "release": release}


def flange_from_tcp(tcp_pose: np.ndarray, flange_to_tcp: np.ndarray) -> np.ndarray:
    return tcp_pose @ np.linalg.inv(flange_to_tcp)


def pose_to_quaternion(matrix: np.ndarray) -> tuple[float, float, float, float]:
    from openaisle_perception.aruco import quaternion_from_matrix  # noqa: PLC0415

    return quaternion_from_matrix(matrix)
