"""Forward and inverse kinematics read from the robot's URDF.

Forward kinematics walks the URDF joint chain exactly as robot_state_publisher
does, so poses agree with TF. Inverse kinematics is damped least squares on
the 6-D pose error, seeded from the current configuration; Cartesian paths
solve a dense sequence of poses along a straight tool line and reject any
step that jumps in joint space (a branch flip). There is no collision
checking: callers keep tool paths on the open side of shelf faces.
"""

from __future__ import annotations

from dataclasses import dataclass
import xml.etree.ElementTree as ET

import numpy as np


def rpy_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr, cp, sp, cy, sy = np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch), np.cos(yaw), np.sin(yaw)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def transform(xyz=(0, 0, 0), rpy=(0, 0, 0)) -> np.ndarray:
    matrix = np.eye(4)
    matrix[:3, :3] = rpy_matrix(*rpy)
    matrix[:3, 3] = xyz
    return matrix


def axis_rotation(axis, angle: float) -> np.ndarray:
    axis = np.asarray(axis, dtype=float) / np.linalg.norm(axis)
    x, y, z = axis
    c, s, t = np.cos(angle), np.sin(angle), 1 - np.cos(angle)
    matrix = np.eye(4)
    matrix[:3, :3] = [[t * x * x + c, t * x * y - s * z, t * x * z + s * y],
                      [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
                      [t * x * z - s * y, t * y * z + s * x, t * z * z + c]]
    return matrix


def rotation_error(current: np.ndarray, target: np.ndarray) -> np.ndarray:
    """Axis-angle vector rotating ``current`` onto ``target`` (both 3x3, world frame)."""
    delta = target @ current.T
    angle = np.arccos(np.clip((np.trace(delta) - 1) / 2, -1.0, 1.0))
    if angle < 1e-9:
        return np.zeros(3)
    axis = np.array([delta[2, 1] - delta[1, 2], delta[0, 2] - delta[2, 0], delta[1, 0] - delta[0, 1]])
    norm = np.linalg.norm(axis)
    if norm < 1e-9:  # angle near pi
        diag = np.clip((np.diag(delta) + 1) / 2, 0, None)
        axis = np.sqrt(diag)
        norm = np.linalg.norm(axis)
    return axis / norm * angle


@dataclass
class Joint:
    name: str
    kind: str
    parent: str
    child: str
    origin: np.ndarray
    axis: np.ndarray


class Chain:
    """A serial chain between two links of a URDF."""

    def __init__(self, urdf_xml: str, base: str, tip: str):
        root = ET.fromstring(urdf_xml)
        joints = {}
        for element in root.findall("joint"):
            origin = element.find("origin")
            xyz = [float(v) for v in origin.attrib.get("xyz", "0 0 0").split()] if origin is not None else [0, 0, 0]
            rpy = [float(v) for v in origin.attrib.get("rpy", "0 0 0").split()] if origin is not None else [0, 0, 0]
            axis = element.find("axis")
            joint = Joint(element.attrib["name"], element.attrib["type"], element.find("parent").attrib["link"],
                          element.find("child").attrib["link"], transform(xyz, rpy),
                          np.array([float(v) for v in axis.attrib["xyz"].split()]) if axis is not None else np.zeros(3))
            joints[joint.child] = joint
        chain, link = [], tip
        while link != base:
            if link not in joints:
                raise ValueError(f"{tip} is not below {base} in the URDF")
            chain.append(joints[link])
            link = joints[link].parent
        self.joints = chain[::-1]
        self.active = [joint.name for joint in self.joints if joint.kind in ("revolute", "continuous", "prismatic")]
        self.limits = {}
        for element in root.findall("joint"):
            limit = element.find("limit")
            if element.attrib["name"] in self.active and limit is not None:
                self.limits[element.attrib["name"]] = (float(limit.attrib.get("lower", -np.pi)),
                                                       float(limit.attrib.get("upper", np.pi)))

    def fk(self, q) -> np.ndarray:
        values = dict(zip(self.active, q))
        pose = np.eye(4)
        for joint in self.joints:
            pose = pose @ joint.origin
            if joint.kind in ("revolute", "continuous"):
                pose = pose @ axis_rotation(joint.axis, values[joint.name])
            elif joint.kind == "prismatic":
                shift = np.eye(4)
                shift[:3, 3] = joint.axis * values[joint.name]
                pose = pose @ shift
        return pose

    def jacobian(self, q, eps: float = 1e-6) -> np.ndarray:
        base = self.fk(q)
        columns = []
        for index in range(len(q)):
            dq = np.array(q, dtype=float)
            dq[index] += eps
            moved = self.fk(dq)
            columns.append(np.concatenate([(moved[:3, 3] - base[:3, 3]) / eps,
                                           rotation_error(base[:3, :3], moved[:3, :3]) / eps]))
        return np.array(columns).T


class ArmKinematics:
    """IK for the arm group (base_footprint -> tool0) plus fixed tool offsets."""

    def __init__(self, urdf_xml: str, base: str, tool0: str):
        self.urdf_xml = urdf_xml
        self.base, self.tool0 = base, tool0
        self.chain = Chain(urdf_xml, base, tool0)
        self.joint_names = self.chain.active

    def fixed_offset(self, frame: str) -> np.ndarray:
        """Transform from tool0 to a link rigidly attached below it."""
        offset = Chain(self.urdf_xml, self.tool0, frame)
        if offset.active:
            raise ValueError(f"{frame} is not rigidly attached to {self.tool0}")
        return offset.fk([])

    def fk(self, q) -> np.ndarray:
        return self.chain.fk(q)

    def joint_origins(self, q) -> list[np.ndarray]:
        """Positions of every moving joint along the chain (base frame), for sampling the arm's body."""
        values = dict(zip(self.chain.active, q))
        pose, points = np.eye(4), []
        for joint in self.chain.joints:
            pose = pose @ joint.origin
            if joint.kind in ("revolute", "continuous"):
                points.append(pose[:3, 3].copy())
                pose = pose @ axis_rotation(joint.axis, values[joint.name])
        return points

    def solve(self, target: np.ndarray, seed, *, iterations: int = 300, tolerance: float = 1e-4,
              damping: float = 0.02) -> np.ndarray | None:
        q = np.array(seed, dtype=float)
        lower = np.array([self.chain.limits.get(n, (-2 * np.pi, 2 * np.pi))[0] for n in self.joint_names])
        upper = np.array([self.chain.limits.get(n, (-2 * np.pi, 2 * np.pi))[1] for n in self.joint_names])
        for _ in range(iterations):
            current = self.fk(q)
            error = np.concatenate([target[:3, 3] - current[:3, 3], rotation_error(current[:3, :3], target[:3, :3])])
            if np.linalg.norm(error[:3]) < tolerance and np.linalg.norm(error[3:]) < 10 * tolerance:
                return q
            jac = self.chain.jacobian(q)
            step = jac.T @ np.linalg.solve(jac @ jac.T + damping ** 2 * np.eye(6), error)
            scale = min(1.0, 0.4 / max(1e-9, np.max(np.abs(step))))
            q = np.clip(q + scale * step, lower, upper)
        return None

    def solve_many(self, target: np.ndarray, seeds) -> np.ndarray | None:
        best = None
        for seed in seeds:
            q = self.solve(target, seed)
            if q is not None and (best is None or np.linalg.norm(q - seeds[0]) < np.linalg.norm(best - seeds[0])):
                best = q
        return best

    def cartesian_path(self, start_q, goal: np.ndarray, *, step_m: float = 0.02, step_rad: float = 0.08,
                       max_joint_jump: float = 0.35) -> list[np.ndarray] | None:
        """Joint waypoints moving tool0 along a straight line (slerped orientation) to ``goal``."""
        start = self.fk(start_q)
        distance = np.linalg.norm(goal[:3, 3] - start[:3, 3])
        turn = np.linalg.norm(rotation_error(start[:3, :3], goal[:3, :3]))
        count = max(1, int(np.ceil(max(distance / step_m, turn / step_rad))))
        axis_angle = rotation_error(start[:3, :3], goal[:3, :3])
        path, q = [], np.array(start_q, dtype=float)
        for index in range(1, count + 1):
            fraction = index / count
            pose = np.eye(4)
            pose[:3, 3] = start[:3, 3] + fraction * (goal[:3, 3] - start[:3, 3])
            pose[:3, :3] = axis_rotation(axis_angle if np.linalg.norm(axis_angle) > 0 else [0, 0, 1],
                                         np.linalg.norm(axis_angle) * fraction)[:3, :3] @ start[:3, :3]
            solution = self.solve(pose, q)
            if solution is None or np.max(np.abs(solution - q)) > max_joint_jump:
                return None
            q = solution
            path.append(q)
        return path
