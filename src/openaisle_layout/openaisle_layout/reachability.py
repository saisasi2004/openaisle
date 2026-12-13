"""Analytic arm-reach pre-check for the mounted UR5.

This is a conservative geometric filter used while generating a layout. It
compares the distance from the shoulder joint to the required flange position
with the arm's rated reach. It ignores joint limits, self-collision and the
shelf geometry, so a slot that passes here can still fail motion planning.
MoveIt IK through ``openaisle_manipulation``'s reachability checker is the
authoritative test, and its results should replace these flags once run.
"""

from __future__ import annotations

from math import cos, hypot, sin

TOOL_KEYS = {"MECHANICAL_GRIP": "mechanical", "PNEUMATIC_SUCTION": "suction"}


def shoulder_position(pose: dict, hardware: dict) -> tuple[float, float, float]:
    """Shoulder joint position in the store frame for a base pose {x, y, yaw}."""
    mx, my, mz = hardware["arm"]["mount_xyz_m"]
    yaw = pose["yaw"]
    return (
        pose["x"] + mx * cos(yaw) - my * sin(yaw),
        pose["y"] + mx * sin(yaw) + my * cos(yaw),
        mz + hardware["arm"]["dh"]["d1"],
    )


def tool_offset(hardware: dict, tool: str) -> float:
    gripper = hardware["dual_gripper"]
    return gripper.get("mount_offset_m", 0.0) + gripper[TOOL_KEYS[tool]]["tcp_offset_m"]


def check(pose: dict, target: tuple[float, float, float], approach: tuple[float, float, float],
          hardware: dict, tool: str) -> dict:
    """Check whether ``tool``'s TCP can reach ``target`` moving along ``approach``.

    ``approach`` is a unit vector pointing from the tool towards the target.
    """
    offset = tool_offset(hardware, tool)
    flange = tuple(t - a * offset for t, a in zip(target, approach))
    shoulder = shoulder_position(pose, hardware)
    distance = hypot(*(f - s for f, s in zip(flange, shoulder)))
    arm = hardware["arm"]
    limit = arm["reach_m"] * arm["reach_margin"]
    if distance > limit:
        reason = f"flange {distance:.3f} m from shoulder exceeds {limit:.3f} m"
    elif distance < arm["min_reach_m"]:
        reason = f"flange {distance:.3f} m from shoulder is inside the {arm['min_reach_m']} m minimum"
    else:
        reason = ""
    return {"tool": tool, "reachable": not reason, "distance_m": round(distance, 4), "reason": reason}
