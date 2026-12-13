"""Localisation and path following for a GooseBot (pure Python).

Localisation: a skid-steer base slips when it turns, so wheel odometry alone
drifts. The localiser takes heading changes from the IMU gyro (integrated
orientation) and distance travelled from wheel odometry, starting from the
robot's known dock pose, and then corrects that prediction with the lidar:
each scan is aligned with the store's occupancy map (likelihood field,
robust Gauss-Newton) and the pose at the scan's timestamp is pulled toward
the match. It publishes the map -> odom correction so the TF tree stays
consistent. The map is the generated plan map, so this assumes the built
store matches its plan; scans that do not fit it are rejected, not forced.

Path following: pure pursuit along corridor waypoints, rotating in place when
the heading error is large, reversing only when the next point is close
behind (leaving a dock), and finishing with a heading alignment. A lidar
corridor check (the robot's own width, straight ahead) stops it before
contact, and it slows down whenever anything is close beside it.

Standoff lanes: a shelf standoff is only 0.6 m from the rack face, about the
radius the Husky sweeps when it turns in place. ``lane_path`` therefore
reshapes a route so the robot enters and leaves a standoff travelling along
the aisle, merging from the aisle centreline on a shallow diagonal, and does
all of its turning on the centreline or in the cross aisles.
"""

from __future__ import annotations

from bisect import bisect_left
from collections import deque
from dataclasses import dataclass, field
from math import atan2, cos, hypot, pi, sin, tan

import numpy as np


def wrap(angle: float) -> float:
    return (angle + pi) % (2 * pi) - pi


@dataclass
class Pose2D:
    x: float
    y: float
    yaw: float


def compose(a: Pose2D, b: Pose2D) -> Pose2D:
    """a (+) b: pose b expressed in frame a, returned in a's parent frame."""
    return Pose2D(a.x + cos(a.yaw) * b.x - sin(a.yaw) * b.y, a.y + sin(a.yaw) * b.x + cos(a.yaw) * b.y,
                  wrap(a.yaw + b.yaw))


def inverse(a: Pose2D) -> Pose2D:
    return Pose2D(-cos(a.yaw) * a.x - sin(a.yaw) * a.y, sin(a.yaw) * a.x - cos(a.yaw) * a.y, wrap(-a.yaw))


class Localizer:
    def __init__(self, start: Pose2D, history_s: float = 2.0):
        self.pose = Pose2D(start.x, start.y, start.yaw)
        self._last_odom: Pose2D | None = None
        self._imu_zero: float | None = None
        self._start_yaw = start.yaw
        self._history: deque[tuple[float, Pose2D]] = deque()
        self._history_s = history_s

    def pose_at(self, stamp: float) -> Pose2D | None:
        """Estimated pose at ``stamp`` (nearest recorded update), if still in the history window."""
        if not self._history or stamp < self._history[0][0] - 0.1 or stamp > self._history[-1][0] + 0.2:
            return None
        stamps = [t for t, _ in self._history]
        index = min(bisect_left(stamps, stamp), len(stamps) - 1)
        if index > 0 and stamp - stamps[index - 1] < stamps[index] - stamp:
            index -= 1
        return self._history[index][1]

    def correct(self, stamp: float, measured: Pose2D, gain: float = 0.5) -> bool:
        """Pull the estimate toward a pose ``measured`` at ``stamp``; history and heading reference follow."""
        then = self.pose_at(stamp)
        if then is None:
            return False
        target = Pose2D(then.x + gain * (measured.x - then.x), then.y + gain * (measured.y - then.y),
                        wrap(then.yaw + gain * wrap(measured.yaw - then.yaw)))
        shift = compose(target, inverse(then))  # rigid map-frame correction
        self.pose = compose(shift, self.pose)
        self._history = deque((t, compose(shift, p)) for t, p in self._history)
        self._start_yaw = wrap(self._start_yaw + shift.yaw)
        return True

    def update(self, odom: Pose2D, imu_yaw: float | None, stamp: float | None = None) -> Pose2D:
        """Advance with a new odometry pose (odom frame) and IMU yaw (any fixed reference)."""
        if imu_yaw is not None and self._imu_zero is None:
            # Reference the gyro heading against the current estimate the first time it is seen.
            self._imu_zero = imu_yaw
            self._start_yaw = self.pose.yaw
        if self._last_odom is None:
            self._last_odom = odom
            self._record(stamp)
            return self.pose
        dx, dy = odom.x - self._last_odom.x, odom.y - self._last_odom.y
        # Distance along the robot's own heading in the odom frame (signed for reversing).
        forward = dx * cos(self._last_odom.yaw) + dy * sin(self._last_odom.yaw)
        if imu_yaw is not None and self._imu_zero is not None:
            yaw = wrap(self._start_yaw + (imu_yaw - self._imu_zero))
        else:
            yaw = wrap(self.pose.yaw + wrap(odom.yaw - self._last_odom.yaw))
        mid = wrap(self.pose.yaw + wrap(yaw - self.pose.yaw) / 2)
        self.pose = Pose2D(self.pose.x + forward * cos(mid), self.pose.y + forward * sin(mid), yaw)
        self._last_odom = odom
        self._record(stamp)
        return self.pose

    def _record(self, stamp: float | None) -> None:
        if stamp is None:
            return
        self._history.append((stamp, self.pose))
        while self._history and self._history[0][0] < stamp - self._history_s:
            self._history.popleft()

    def map_to_odom(self) -> Pose2D:
        """Transform map -> odom such that map_T_base = map_T_odom * odom_T_base."""
        odom = self._last_odom or Pose2D(0, 0, 0)
        yaw = wrap(self.pose.yaw - odom.yaw)
        c, s = cos(yaw), sin(yaw)
        return Pose2D(self.pose.x - (c * odom.x - s * odom.y), self.pose.y - (s * odom.x + c * odom.y), yaw)


class ScanMatcher:
    """Aligns 2-D lidar points with an occupancy map by minimising distance to the nearest obstacle.

    ``occupied`` is a boolean grid with row 0 at the map's minimum y; ``origin`` is the world position of
    cell (0, 0)'s corner. Points farther than ``outlier_m`` from any mapped obstacle (people, other
    robots, loose items) are ignored, and the rest are Huber-weighted.
    """

    def __init__(self, occupied: np.ndarray, resolution: float, origin: tuple[float, float], *,
                 outlier_m: float = 0.5, huber_m: float = 0.1):
        from scipy.ndimage import distance_transform_edt

        self.resolution, self.origin = resolution, np.asarray(origin, dtype=float)
        self.dist = distance_transform_edt(~occupied) * resolution
        self.grad_y, self.grad_x = np.gradient(self.dist, resolution)
        self.outlier_m, self.huber_m = outlier_m, huber_m

    def _lookup(self, world: np.ndarray):
        cells = (world - self.origin) / self.resolution - 0.5
        col, row = cells[:, 0], cells[:, 1]
        rows, cols = self.dist.shape
        inside = (col >= 0) & (col < cols - 1) & (row >= 0) & (row < rows - 1)
        c0, r0 = np.floor(col[inside]).astype(int), np.floor(row[inside]).astype(int)
        fc, fr = col[inside] - c0, row[inside] - r0
        d = (self.dist[r0, c0] * (1 - fc) * (1 - fr) + self.dist[r0, c0 + 1] * fc * (1 - fr)
             + self.dist[r0 + 1, c0] * (1 - fc) * fr + self.dist[r0 + 1, c0 + 1] * fc * fr)
        ri, ci = np.rint(row[inside]).astype(int), np.rint(col[inside]).astype(int)
        return inside, d, self.grad_x[ri, ci], self.grad_y[ri, ci]

    def mapped(self, pose: Pose2D, points: np.ndarray, tolerance: float = 0.10) -> np.ndarray:
        """Boolean mask of robot-frame points that lie on mapped structure (racks, walls, stations)."""
        c, s = np.cos(pose.yaw), np.sin(pose.yaw)
        world = points @ np.array([[c, s], [-s, c]]) + np.array([pose.x, pose.y])
        inside, d, _, _ = self._lookup(world)
        mask = np.zeros(len(points), dtype=bool)
        mask[np.flatnonzero(inside)] = d < tolerance
        return mask

    def match(self, guess: Pose2D, points: np.ndarray, iterations: int = 12) -> tuple[Pose2D, float]:
        """Refine ``guess`` so ``points`` (N x 2, robot frame) fall on mapped obstacles.

        Returns the refined pose and the fraction of points within 0.1 m of the map.
        """
        x = np.array([guess.x, guess.y, guess.yaw])
        for _ in range(iterations):
            c, s = np.cos(x[2]), np.sin(x[2])
            world = points @ np.array([[c, s], [-s, c]]) + x[:2]
            inside, d, gx, gy = self._lookup(world)
            px, py = points[inside, 0], points[inside, 1]
            keep = d < self.outlier_m
            if keep.sum() < 20:
                return guess, 0.0
            d, gx, gy, px, py = d[keep], gx[keep], gy[keep], px[keep], py[keep]
            jac = np.stack([gx, gy, gx * (-s * px - c * py) + gy * (c * px - s * py)], axis=1)
            weight = np.where(d < self.huber_m, 1.0, self.huber_m / np.maximum(d, 1e-9))
            hessian = jac.T @ (jac * weight[:, None]) + 1e-3 * np.eye(3)
            step = -np.linalg.solve(hessian, jac.T @ (weight * d))
            step[:2] = np.clip(step[:2], -0.1, 0.1)
            step[2] = np.clip(step[2], -0.05, 0.05)
            x += step
            if np.abs(step).max() < 1e-4:
                break
        c, s = np.cos(x[2]), np.sin(x[2])
        inside, d, _, _ = self._lookup(points @ np.array([[c, s], [-s, c]]) + x[:2])
        score = float(np.mean(d < 0.1)) * inside.mean() if len(d) else 0.0
        return Pose2D(float(x[0]), float(x[1]), wrap(float(x[2]))), score


def scan_points(ranges, angle_min: float, increment: float, mount: tuple[float, float, float], *,
                range_min: float, range_max: float, stride: int = 3,
                body: tuple[float, float, float, float] | None = None) -> np.ndarray:
    """Valid lidar returns as N x 2 points in the robot frame (lidar at ``mount`` = x, y, yaw).

    ``body`` (x_min, x_max, y_min, y_max) drops returns from the robot's own arm and tote.
    """
    r = np.asarray(ranges, dtype=float)[::stride]
    angles = angle_min + increment * stride * np.arange(len(r)) + mount[2]
    valid = np.isfinite(r) & (r > range_min) & (r < range_max * 0.98)
    r, angles = r[valid], angles[valid]
    points = np.stack([mount[0] + r * np.cos(angles), mount[1] + r * np.sin(angles)], axis=1)
    if body is not None:
        x0, x1, y0, y1 = body
        mine = (points[:, 0] > x0) & (points[:, 0] < x1) & (points[:, 1] > y0) & (points[:, 1] < y1)
        points = points[~mine]
    return points


@dataclass(frozen=True)
class Lane:
    """A standoff line beside a rack face.

    (x, y) is a point on it, ``axis`` its direction, (centre_dx, centre_dy) the offset to the aisle
    centreline, and [start, end] the rack's extent measured along the lane from (x, y).
    """
    x: float
    y: float
    axis: float
    centre_dx: float
    centre_dy: float
    start: float
    end: float
    merge: float = 0.0  # length of the diagonal from the centre line; 0 uses lane_path's default

    def inside(self, point, margin: float = 0.3) -> bool:
        """Whether a waypoint lies in this lane's corridor (not in a cross aisle or a neighbouring aisle)."""
        reach = max(1.5, hypot(self.centre_dx, self.centre_dy) + 0.3)
        return self.start - margin <= self.along(point) <= self.end + margin and abs(self.lateral(point)) < reach

    def along(self, point) -> float:
        return (point[0] - self.x) * cos(self.axis) + (point[1] - self.y) * sin(self.axis)

    def lateral(self, point) -> float:
        return -(point[0] - self.x) * sin(self.axis) + (point[1] - self.y) * cos(self.axis)

    def at(self, along: float, centre: bool = False) -> tuple[float, float]:
        x, y = self.x + along * cos(self.axis), self.y + along * sin(self.axis)
        return (x + self.centre_dx, y + self.centre_dy) if centre else (x, y)

    def same_line(self, other: "Lane") -> bool:
        return abs(wrap(2 * (self.axis - other.axis))) < 0.05 and abs(self.lateral((other.x, other.y))) < 0.05


def _sign(value: float) -> float:
    return 1.0 if value >= 0 else -1.0


def lane_path(start: Pose2D, path: list[tuple[float, float]], goal_yaw: float, *, start_lane: Lane | None = None,
              goal_lane: Lane | None = None, lead: float = 1.0, merge: float = 2.0,
              hop: float = 1.4) -> tuple[list[tuple[float, float]], float, int]:
    """Reshape ``path`` (ending at the goal; the start excluded) around standoff lanes.

    Returns the new path, the final heading and how many leading waypoints may be driven in reverse
    (leaving a lane backwards). At a standoff the heading may be either direction along the aisle:
    the one the robot arrives with, so it never has to turn round beside a rack.
    """
    goal = path[-1]
    if start_lane and goal_lane and start_lane.same_line(goal_lane) and \
            abs(goal_lane.along(goal) - goal_lane.along((start.x, start.y))) <= hop:
        # Short hop along the same face: drive straight along the lane, forwards or backwards.
        heading = _sign(cos(start.yaw - goal_lane.axis))
        return [goal], goal_lane.axis if heading > 0 else wrap(goal_lane.axis + pi), 1
    middle = list(path[:-1])
    head: list[tuple[float, float]] = []
    if start_lane is not None:
        here = start_lane.along((start.x, start.y))
        far = next((p for p in middle + [goal] if abs(start_lane.along(p) - here) > 0.3), goal)
        sign = _sign(start_lane.along(far) - here)
        out = start_lane.merge or merge
        head = [start_lane.at(here + sign * lead), start_lane.at(here + sign * (lead + out), centre=True)]
        reach = sign * (here + sign * (lead + out))
        while middle and sign * start_lane.along(middle[0]) <= reach + 0.3 and start_lane.inside(middle[0]):
            middle.pop(0)
    tail = [goal]
    if goal_lane is not None:
        target = goal_lane.along(goal)
        prior = next((p for p in reversed([(start.x, start.y)] + head + middle)
                      if abs(goal_lane.along(p) - target) > 0.3), (start.x, start.y))
        sign = _sign(target - goal_lane.along(prior))  # +1: arriving in the lane's direction
        entry = target - sign * (lead + (goal_lane.merge or merge))
        tail = [goal_lane.at(entry, centre=True), goal_lane.at(target - sign * lead), goal]
        goal_yaw = goal_lane.axis if sign > 0 else wrap(goal_lane.axis + pi)
        while middle and sign * goal_lane.along(middle[-1]) >= sign * entry - 0.3 and goal_lane.inside(middle[-1]):
            middle.pop()
        previous = (head + middle)[-1] if head + middle else (start.x, start.y)
        centre_offset = hypot(goal_lane.centre_dx, goal_lane.centre_dy)
        if sign * (goal_lane.along(previous) - entry) > 0 and \
                sign * (target - sign * lead - goal_lane.along(previous)) >= centre_offset / tan(0.6) and \
                abs(abs(goal_lane.lateral(previous)) - centre_offset) < 0.3:
            tail.pop(0)  # already on the centreline inside the merge point: merge from there, no hairpin
    return head + middle + tail, goal_yaw, max(1, len(head))


def keep_right(path: list[tuple[float, float]], start: Pose2D, travel_ys: list[float], offset: float,
               tolerance: float = 0.05) -> list[tuple[float, float]]:
    """Shift cross-aisle travel to the right of its direction so oncoming robots pass each other.

    Waypoints on a cross aisle's travel line (y in ``travel_ys``) that belong to a segment running
    along it move ``offset`` to the right of that segment's direction. The final waypoint stays put.
    """
    points = [(start.x, start.y)] + list(path)

    def along_line(a, b):
        return any(abs(a[1] - y) < tolerance and abs(b[1] - y) < tolerance for y in travel_ys) and \
            abs(b[0] - a[0]) > tolerance

    shifted = []
    for index in range(1, len(points)):
        point = points[index]
        direction = 0.0
        if along_line(points[index - 1], point):
            direction = _sign(point[0] - points[index - 1][0])
        elif index + 1 < len(points) and along_line(point, points[index + 1]):
            direction = _sign(points[index + 1][0] - point[0])
        if direction and index < len(points) - 1:
            point = (point[0], point[1] - direction * offset)  # right of +x travel is -y
        shifted.append(point)
    return shifted


@dataclass
class FollowerSettings:
    max_speed: float = 1.0        # Husky A200 top speed
    max_turn: float = 2.0         # Husky A200 limit
    lookahead: float = 0.6
    rotate_threshold: float = 0.55
    goal_tolerance: float = 0.06
    yaw_tolerance: float = 0.05
    reverse_distance: float = 1.6
    sharp_turn: float = 1.0       # rad; at sharper corners the robot drives to the vertex and turns there
    corner_tolerance: float = 0.12
    stop_distance: float = 0.30   # free gap ahead of the bumper below which the robot stops
    slow_distance: float = 1.2
    near_speed: float = 0.5       # speed limit with an obstacle close beside the robot
    corner_speed: float = 0.4     # speed when arriving at a sharp corner, where it stops to turn


@dataclass
class Follower:
    """Pure pursuit on the path's line segments (not its vertices), so the robot stays on corridor lines."""
    path: list[tuple[float, float]]
    goal_yaw: float
    settings: FollowerSettings = field(default_factory=FollowerSettings)
    index: int = 0
    reversing: bool = False
    done: bool = False
    # Segments [0, reverse_points) may be driven backwards; beyond them only a short final one (docking).
    reverse_points: int = 1
    origin: tuple[float, float] | None = None

    def _segment(self, index: int):
        a = self.origin if index == 0 else self.path[index - 1]
        b = self.path[index]
        dx, dy = b[0] - a[0], b[1] - a[1]
        return a, b, dx, dy, hypot(dx, dy)

    def _project(self, pose: Pose2D, index: int) -> tuple[float, float]:
        """(distance along the segment from its start, distance from the segment)."""
        a, b, dx, dy, length = self._segment(index)
        if length < 1e-6:
            return 0.0, hypot(pose.x - b[0], pose.y - b[1])
        along = ((pose.x - a[0]) * dx + (pose.y - a[1]) * dy) / length
        t = min(max(along / length, 0.0), 1.0)
        return along, hypot(pose.x - a[0] - t * dx, pose.y - a[1] - t * dy)

    def _carrot(self, pose: Pose2D, along: float, index: int, step: float = 0.02) -> tuple[float, float]:
        """First point on the path ahead of the projection that is ``lookahead`` away from the robot.

        Measured from the robot, not along the path, so a hairpin cannot put the target under the robot.
        Past the goal the final segment is extended, which pulls the robot onto its line.
        """
        lookahead = self.settings.lookahead
        position = max(along, 0.0)
        last = len(self.path) - 1
        while True:
            a, b, dx, dy, length = self._segment(index)
            if length < 1e-6:
                if index == last:
                    return b
                index, position = index + 1, 0.0
                continue
            limit = length + (3 * lookahead if index == last else 0.0)
            while position <= limit:
                x, y = a[0] + dx / length * position, a[1] + dy / length * position
                if hypot(x - pose.x, y - pose.y) >= lookahead:
                    return x, y
                position += step
            if index == last:
                return x, y
            if self._turn_at(index) > self.settings.sharp_turn:
                return b  # do not cut a sharp corner
            index, position = index + 1, 0.0

    def _turn_at(self, index: int) -> float:
        """Heading change at the end of segment ``index``."""
        _, _, dx, dy, length = self._segment(index)
        _, _, nx, ny, next_length = self._segment(index + 1)
        if length < 1e-6 or next_length < 1e-6:
            return 0.0
        return abs(wrap(atan2(ny, nx) - atan2(dy, dx)))

    def command(self, pose: Pose2D, clearance: float | None = None, near: bool = False) -> tuple[float, float, str]:
        """Return (linear, angular, state).

        ``clearance`` is the free gap ahead of the bumper; ``near`` says something is close beside the robot.
        """
        s = self.settings
        if self.done:
            return 0.0, 0.0, "done"
        if self.origin is None:
            self.origin = (pose.x, pose.y)
        last = len(self.path) - 1
        while self.index < last:
            along, off = self._project(pose, self.index)
            next_along, next_off = self._project(pose, self.index + 1)
            a, b, _, _, length = self._segment(self.index)
            at_corner = hypot(b[0] - pose.x, b[1] - pose.y) < s.corner_tolerance
            if self._turn_at(self.index) > s.sharp_turn:
                advance = at_corner or along >= length + s.corner_tolerance
            else:
                advance = along >= length or at_corner or (next_off + 0.01 < off and next_along >= 0.0)
            if advance:
                self.index += 1
            else:
                break
        along, _ = self._project(pose, self.index)
        goal = self.path[last]
        final = self.index == last
        remaining = self._segment(last)[4] - along if final else hypot(goal[0] - pose.x, goal[1] - pose.y)
        if final and (abs(remaining) < s.goal_tolerance or hypot(goal[0] - pose.x, goal[1] - pose.y) < s.goal_tolerance):
            error = wrap(self.goal_yaw - pose.yaw)
            if abs(error) < s.yaw_tolerance:
                self.done = True
                return 0.0, 0.0, "done"
            return 0.0, max(-s.max_turn, min(s.max_turn, 1.5 * error)), "aligning"
        # Overshot the goal: back up to it directly.
        tx, ty = goal if final and remaining < 0 else self._carrot(pose, along, self.index)
        distance = hypot(tx - pose.x, ty - pose.y)
        error = wrap(atan2(ty - pose.y, tx - pose.x) - pose.yaw)
        behind = abs(error) > pi / 2
        short_final = final and abs(remaining) < s.reverse_distance
        if behind and (self.index < self.reverse_points or short_final):
            self.reversing = True
            error = wrap(error + pi)
            if abs(error) > s.rotate_threshold:
                return 0.0, max(-s.max_turn, min(s.max_turn, 1.5 * error)), "rotating"
            speed = min(0.25, abs(remaining) + 0.05) if final else 0.25
            # Rotation has the same sense whichever way the robot drives; error is relative to its rear.
            return -speed, max(-s.max_turn, min(s.max_turn, speed * 2 * sin(error) / max(distance, 1e-3))), \
                "reversing"
        self.reversing = False
        if abs(error) > s.rotate_threshold:
            return 0.0, max(-s.max_turn, min(s.max_turn, 1.5 * error)), "rotating"
        speed = min(s.max_speed, 0.8 * remaining + 0.1) if final else s.max_speed
        if not final and self._turn_at(self.index) > s.sharp_turn:
            # Brake towards a corner the robot will turn on the spot at.
            corner = self.path[self.index]
            speed = min(speed, s.corner_speed + 0.8 * hypot(corner[0] - pose.x, corner[1] - pose.y))
        if near:
            speed = min(speed, s.near_speed)
        if clearance is not None:
            if clearance < s.stop_distance:
                return 0.0, 0.0, "blocked"
            if clearance < s.slow_distance:
                speed = min(speed, 0.2 + 0.6 * (clearance - s.stop_distance))
        curvature = 2 * sin(error) / max(distance, 1e-3)
        return speed, max(-s.max_turn, min(s.max_turn, speed * curvature)), "driving"


def corridor_clearance(points: np.ndarray, *, front: float, half_width: float, body=None) -> tuple[float, float]:
    """(free gap ahead of the bumper within the robot's width, closest return to the footprint).

    ``points`` are lidar returns in the robot frame; ``body`` (x_min, x_max, y_min, y_max) is the footprint.
    """
    if len(points) == 0:
        return float("inf"), float("inf")
    x, y = points[:, 0], points[:, 1]
    ahead = (x > front) & (np.abs(y) < half_width)
    gap = float(np.min(x[ahead]) - front) if ahead.any() else float("inf")
    if body is None:
        return gap, float("inf")
    x0, x1, y0, y1 = body
    dx = np.maximum(np.maximum(x0 - x, x - x1), 0.0)
    dy = np.maximum(np.maximum(y0 - y, y - y1), 0.0)
    return gap, float(np.min(np.hypot(dx, dy)))
