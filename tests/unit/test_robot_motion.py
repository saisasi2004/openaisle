"""Kinematics, localisation and path following on the real GooseBot URDF."""

from math import cos, hypot, pi, sin
from pathlib import Path

import numpy as np
import pytest
import yaml

from openaisle_robot.kinematics import ArmKinematics
from openaisle_robot.motion import Follower, Lane, Localizer, Pose2D, ScanMatcher, corridor_clearance, keep_right, lane_path, scan_points, wrap

ROOT = Path(__file__).resolve().parents[2]
HARDWARE = ROOT / "config" / "robots" / "husky_ur5_dual_gripper.yaml"


@pytest.fixture(scope="module")
def arm():
    pytest.importorskip("xacro")
    from openaisle_gazebo.description import robot_description

    urdf = robot_description(str(HARDWARE), "goose_bot_1", "/tmp/controllers.yaml")
    return ArmKinematics(urdf, "goose_bot_1/base_footprint", "goose_bot_1/ur5_tool0")


def test_ik_round_trips_reachable_poses(arm):
    observe = yaml.safe_load(HARDWARE.read_text())["arm"]["observe_joint_positions"]
    rng = np.random.default_rng(3)
    for _ in range(8):
        q_true = np.array(observe) + rng.uniform(-0.4, 0.4, 6)
        target = arm.fk(q_true)
        q = arm.solve(target, observe)
        assert q is not None
        assert np.allclose(arm.fk(q)[:3, 3], target[:3, 3], atol=2e-4)
        assert np.allclose(arm.fk(q)[:3, :3], target[:3, :3], atol=2e-3)


def test_tool_offsets_come_from_the_urdf(arm):
    hw = yaml.safe_load(HARDWARE.read_text())["dual_gripper"]
    suction = arm.fixed_offset("goose_bot_1/suction_tcp")
    mechanical = arm.fixed_offset("goose_bot_1/mechanical_tcp")
    angle = np.degrees(np.arccos(suction[:3, 2] @ [0, 0, 1]))
    assert angle == pytest.approx(np.degrees(hw["bracket_angle_rad"]), abs=0.1)
    assert np.degrees(np.arccos(suction[:3, 2] @ mechanical[:3, 2])) == pytest.approx(
        2 * np.degrees(hw["bracket_angle_rad"]), abs=0.1)


def test_joint_origins_follow_the_arm(arm):
    observe = yaml.safe_load(HARDWARE.read_text())["arm"]["observe_joint_positions"]
    points = arm.joint_origins(observe)
    assert len(points) == 6
    # Consecutive UR5 joints are at most one link length apart, and the last is next to the flange.
    assert all(np.linalg.norm(b - a) < 0.45 for a, b in zip(points, points[1:]))
    assert np.linalg.norm(points[-1] - arm.fk(observe)[:3, 3]) < 0.12


def test_cartesian_path_keeps_the_tool_on_a_straight_line(arm):
    observe = yaml.safe_load(HARDWARE.read_text())["arm"]["observe_joint_positions"]
    start = arm.fk(observe)
    goal = start.copy()
    goal[:3, 3] += [0.0, 0.15, -0.10]
    path = arm.cartesian_path(observe, goal)
    assert path is not None and len(path) > 5
    for q in path:
        p = arm.fk(q)[:3, 3]
        along = (p - start[:3, 3]) @ (goal[:3, 3] - start[:3, 3]) / np.linalg.norm(goal[:3, 3] - start[:3, 3]) ** 2
        closest = start[:3, 3] + along * (goal[:3, 3] - start[:3, 3])
        assert np.linalg.norm(p - closest) < 2e-3
    assert np.allclose(arm.fk(path[-1])[:3, 3], goal[:3, 3], atol=2e-4)


def test_localizer_uses_imu_heading_despite_skid_slip():
    loc = Localizer(Pose2D(2.0, 1.0, pi / 2))
    loc.update(Pose2D(0, 0, 0), imu_yaw=0.3)
    # Drive 1 m forward, then turn in place: odometry over-reports the turn by 20 %.
    loc.update(Pose2D(1.0, 0, 0), imu_yaw=0.3)
    loc.update(Pose2D(1.0, 0, 1.2 * pi / 2), imu_yaw=0.3 + pi / 2)
    pose = loc.update(Pose2D(1.0 + cos(1.2 * pi / 2), sin(1.2 * pi / 2), 1.2 * pi / 2), imu_yaw=0.3 + pi / 2)
    assert (pose.x, pose.y) == pytest.approx((1.0, 2.0), abs=1e-6)
    assert abs(wrap(pose.yaw - pi)) < 1e-6
    tf = loc.map_to_odom()
    odom = Pose2D(1.0 + cos(1.2 * pi / 2), sin(1.2 * pi / 2), 1.2 * pi / 2)
    x = tf.x + cos(tf.yaw) * odom.x - sin(tf.yaw) * odom.y
    y = tf.y + sin(tf.yaw) * odom.x + cos(tf.yaw) * odom.y
    assert (x, y) == pytest.approx((pose.x, pose.y), abs=1e-6)


def test_localizer_references_a_late_imu_against_the_current_estimate():
    loc = Localizer(Pose2D(0.0, 0.0, 0.0))
    loc.update(Pose2D(0, 0, 0), imu_yaw=None)
    loc.update(Pose2D(1.0, 0, 0.5), imu_yaw=None)  # wheels claim a turn before any IMU data
    loc.update(Pose2D(1.0, 0, 3.0), imu_yaw=2.0)   # first IMU reading becomes the reference
    pose = loc.update(Pose2D(1.0, 0, 3.0), imu_yaw=2.0)  # wheels slip, IMU says no rotation
    assert pose.yaw == pytest.approx(0.5, abs=1e-6)


def _room(resolution=0.05):
    """10 x 8 m room with two rack-like blocks, row 0 at y = 0."""
    grid = np.zeros((160, 200), dtype=bool)
    grid[:2, :] = grid[-2:, :] = grid[:, :2] = grid[:, -2:] = True
    grid[40:120, 60:78] = True
    grid[40:120, 120:138] = True
    return grid, resolution


def _cast(grid, resolution, pose, mount=(0.42, 0.0, 0.0), count=360, fov=4.712):
    ranges = []
    lx, ly = pose.x + cos(pose.yaw) * mount[0], pose.y + sin(pose.yaw) * mount[0]
    for i in range(count):
        angle = pose.yaw - fov / 2 + i * fov / (count - 1)
        r = 0.1
        while r < 20.0:
            col, row = int((lx + r * cos(angle)) / resolution), int((ly + r * sin(angle)) / resolution)
            if not (0 <= row < grid.shape[0] and 0 <= col < grid.shape[1]) or grid[row, col]:
                break
            r += 0.01
        ranges.append(r)
    return ranges, -fov / 2, fov / (count - 1)


def test_scan_matcher_recovers_pose_offset_from_the_map():
    grid, res = _room()
    matcher = ScanMatcher(grid, res, (0.0, 0.0))
    truth = Pose2D(4.8, 2.2, 0.4)
    ranges, angle_min, inc = _cast(grid, res, truth)
    points = scan_points(ranges, angle_min, inc, (0.42, 0.0, 0.0), range_min=0.12, range_max=20.0, stride=1)
    pose, score = matcher.match(Pose2D(5.05, 2.0, 0.47), points)
    assert score > 0.8
    assert hypot(pose.x - truth.x, pose.y - truth.y) < 0.04 and abs(wrap(pose.yaw - truth.yaw)) < 0.01


def test_scan_matcher_tells_mapped_structure_from_unmapped_obstacles():
    grid, res = _room()
    matcher = ScanMatcher(grid, res, (0.0, 0.0))
    pose = Pose2D(2.0, 4.0, 0.0)
    # (1.0, 0.0) robot frame is world (3.0, 4.0): the face of the first block (x = 3.0). (0.5, 0.0) is open floor.
    mask = matcher.mapped(pose, np.array([[1.0, 0.0], [0.5, 0.0]]))
    assert mask.tolist() == [True, False]


def test_localizer_correction_applies_at_the_scan_time():
    loc = Localizer(Pose2D(0.0, 0.0, 0.0))
    loc.update(Pose2D(0, 0, 0), imu_yaw=0.0, stamp=0.0)
    loc.update(Pose2D(1.0, 0, 0), imu_yaw=0.0, stamp=1.0)
    loc.update(Pose2D(2.0, 0, 0), imu_yaw=0.0, stamp=2.0)
    # A scan taken at t=1 says the robot was really at (1.0, 0.2) facing +0.1 rad.
    assert loc.correct(1.0, Pose2D(1.0, 0.2, 0.1), gain=1.0)
    assert (loc.pose.x, loc.pose.y) == pytest.approx((1.0 + cos(0.1), 0.2 + sin(0.1)), abs=1e-6)
    assert loc.pose.yaw == pytest.approx(0.1)
    # The heading reference moved with the correction, so the next IMU update keeps it.
    pose = loc.update(Pose2D(2.0, 0, 0), imu_yaw=0.0, stamp=3.0)
    assert pose.yaw == pytest.approx(0.1)
    assert not loc.correct(-5.0, Pose2D(0, 0, 0))


# Rack face at x = -8.05 spanning y -3.5..3.5; standoff lane 0.6 m east of it, aisle centre at x = -6.8.
LANE = Lane(-7.45, -3.15, pi / 2, 0.65, 0.0, -0.35, 6.65)
OTHER_FACE = Lane(-6.15, -3.15, pi / 2, -0.65, 0.0, -0.35, 6.65)


def _sweep(path, goal_yaw, reverse_points, start):
    """Drive the follower and report the closest approach to the rack face and any in-place turn near it."""
    follower, pose = Follower(path, goal_yaw, reverse_points=reverse_points), start
    nearest, turn_near_face = 9.0, 0.0
    for _ in range(6000):
        v, w, state = follower.command(pose)
        if state == "done":
            return pose, nearest, turn_near_face
        if -3.6 < pose.y < 3.6 and pose.x > -8.05:
            if v == 0.0 and pose.x + 8.05 < 1.0:
                turn_near_face += abs(w) * 0.05
            nearest = min(nearest, pose.x + 8.05)
        pose = Pose2D(pose.x + v * cos(pose.yaw) * 0.05, pose.y + v * sin(pose.yaw) * 0.05, pose.yaw + w * 0.05)
    raise AssertionError("follower did not finish")


def test_lane_path_enters_a_standoff_along_the_aisle():
    graph = [(-7.6, -5.09), (-6.8, -5.09), (-6.8, -3.5), (-6.8, -3.15), (-7.45, -3.15)]
    path, yaw, back = lane_path(Pose2D(-9.5, -5.09, 0.0), graph, pi / 2, goal_lane=LANE)
    assert path[-1] == (-7.45, -3.15) and yaw == pytest.approx(pi / 2)
    assert (-6.8, -3.5) not in path and (-6.8, -3.15) not in path
    pose, nearest, turned = _sweep(path, yaw, back, Pose2D(-9.5, -5.09, 0.0))
    assert abs(pose.x + 7.45) < 0.07 and abs(pose.y + 3.15) < 0.07
    assert nearest > 0.55 and turned < 0.6  # never closer than the standoff, at most a small final alignment


def test_lane_path_arriving_from_the_far_end_keeps_the_arrival_heading():
    graph = [(-6.8, 7.0), (-6.8, 3.5), (-6.8, 3.15), (-6.8, 2.45), (-7.45, 2.45)]
    path, yaw, back = lane_path(Pose2D(-6.8, 7.5, -pi / 2), graph, pi / 2, goal_lane=LANE)
    assert yaw == pytest.approx(-pi / 2)
    pose, nearest, turned = _sweep(path, yaw, back, Pose2D(-6.8, 7.5, -pi / 2))
    assert abs(pose.y - 2.45) < 0.07 and nearest > 0.55 and turned < 0.6


def test_lane_path_leaves_one_face_and_reaches_the_opposite_face():
    start = Pose2D(-7.45, 0.35, pi / 2)
    graph = [(-6.8, 0.35), (-6.8, -0.35), (-6.15, -0.35)]
    path, yaw, back = lane_path(start, graph, pi / 2, start_lane=LANE, goal_lane=OTHER_FACE)
    pose, nearest, turned = _sweep(path, yaw, back, start)
    assert abs(pose.x + 6.15) < 0.07 and abs(pose.y + 0.35) < 0.07
    assert nearest > 0.55 and turned < 0.6


def test_lane_path_crossing_the_aisle_turns_on_the_centreline():
    start = Pose2D(-7.45, -2.45, pi / 2)
    graph = [(-6.8, -2.45), (-6.8, -1.75), (-6.8, -1.05), (-6.15, -1.05)]
    path, yaw, back = lane_path(start, graph, pi / 2, start_lane=LANE, goal_lane=OTHER_FACE)
    for a, b in zip(path, path[1:]):  # no sideways hop between lanes
        assert abs(b[1] - a[1]) > 0.5 or abs(b[0] - a[0]) < 0.01
    pose, nearest, turned = _sweep(path, yaw, back, start)
    assert abs(pose.x + 6.15) < 0.07 and abs(pose.y + 1.05) < 0.07 and nearest > 0.55 and turned < 0.6


def test_keep_right_separates_oncoming_robots_on_a_cross_aisle():
    eastbound = keep_right([(-6.8, -5.09), (3.4, -5.09), (3.4, -3.5)], Pose2D(-9.0, -5.09, 0.0), [-5.09], 0.4)
    westbound = keep_right([(-6.8, -5.09), (-9.0, -5.09)], Pose2D(3.4, -5.09, pi), [-5.09], 0.4)
    assert np.allclose(eastbound, [(-6.8, -5.49), (3.4, -5.49), (3.4, -3.5)])
    assert np.allclose(westbound, [(-6.8, -4.69), (-9.0, -5.09)])  # the goal itself is not moved
    assert keep_right([(0.0, 1.0), (0.0, 2.0)], Pose2D(0, 0, 0), [-5.09], 0.4) == [(0.0, 1.0), (0.0, 2.0)]


def test_lane_path_reaches_a_station_bin_alongside_its_table():
    # Bin approach 0.455 m from a table face at y = 7.5; the cross aisle's travel line is y = 5.34.
    bin_lane = Lane(-0.35, 7.045, 0.0, 0.0, 5.34 - 7.045, -20.0, 20.0, merge=2.6 * 1.705)
    graph = [(-5.0, 5.34), (-0.35, 5.34), (-0.35, 7.045)]
    start = Pose2D(-9.0, 5.34, 0.0)
    path, yaw, back = lane_path(start, graph, 0.0, goal_lane=bin_lane)
    assert (-0.35, 5.34) not in path and yaw == pytest.approx(0.0)
    follower, pose, worst = Follower(path, yaw, reverse_points=back), start, 9.0
    for _ in range(8000):
        v, w, state = follower.command(pose)
        if state == "done":
            break
        pose = Pose2D(pose.x + v * cos(pose.yaw) * 0.05, pose.y + v * sin(pose.yaw) * 0.05, pose.yaw + w * 0.05)
        corners = [pose.y + cx * sin(pose.yaw) + cy * cos(pose.yaw) for cx in (-0.5, 0.5) for cy in (-0.34, 0.34)]
        worst = min(worst, 7.5 - max(corners))
    assert state == "done" and abs(pose.x + 0.35) < 0.07 and abs(pose.y - 7.045) < 0.07
    assert worst > 0.03  # the robot's corners never touch the table


def test_lane_path_short_hop_on_the_same_face_drives_straight():
    start = Pose2D(-7.45, 0.35, -pi / 2)
    path, yaw, back = lane_path(start, [(-6.8, 0.35), (-6.8, 1.05), (-7.45, 1.05)], pi / 2, start_lane=LANE, goal_lane=LANE)
    assert path == [(-7.45, 1.05)] and yaw == pytest.approx(-pi / 2)
    pose, nearest, turned = _sweep(path, yaw, back, start)
    assert abs(pose.y - 1.05) < 0.07 and turned < 0.1


def _drive(follower, pose, steps=3000, dt=0.05, clearance=None):
    for _ in range(steps):
        v, w, state = follower.command(pose, clearance)
        if state == "done":
            return pose, True
        pose = Pose2D(pose.x + v * cos(pose.yaw) * dt, pose.y + v * sin(pose.yaw) * dt, pose.yaw + w * dt)
    return pose, False


def test_follower_reaches_goal_through_corridor_waypoints():
    path = [(0, 0), (0, 3), (2.5, 3), (2.5, 6)]
    pose, done = _drive(Follower(path, goal_yaw=pi / 2), Pose2D(0, 0, -pi / 2))
    assert done and abs(pose.x - 2.5) < 0.07 and abs(pose.y - 6) < 0.07 and abs(wrap(pose.yaw - pi / 2)) < 0.06


def test_follower_reverses_out_of_a_dock_and_stops_when_blocked():
    pose, done = _drive(Follower([(0, 1.0)], goal_yaw=-pi / 2), Pose2D(0, 0, -pi / 2))
    assert done and abs(pose.y - 1.0) < 0.07 and abs(wrap(pose.yaw + pi / 2)) < 0.06
    v, w, state = Follower([(0, 5)], goal_yaw=pi / 2).command(Pose2D(0, 0, pi / 2), clearance=0.2)
    assert (v, w, state) == (0.0, 0.0, "blocked")


def test_corridor_clearance_sees_only_what_is_in_the_robots_path():
    # A rack face 0.26 m beside the robot runs parallel to travel; a box sits 0.8 m ahead of the bumper.
    face = np.stack([np.linspace(-2, 3, 60), np.full(60, 0.60)], axis=1)
    box = np.array([[1.30, 0.10], [1.30, -0.10]])
    gap, beside = corridor_clearance(np.vstack([face, box]), front=0.5, half_width=0.40,
                                     body=(-0.5, 0.5, -0.34, 0.34))
    assert gap == pytest.approx(0.8) and beside == pytest.approx(0.26)
    assert corridor_clearance(face, front=0.5, half_width=0.40)[0] == float("inf")
