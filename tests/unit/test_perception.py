"""Perception on synthetic images with known ground truth (labelled test fixtures)."""

import cv2
import numpy as np
import pytest

from openaisle_layout.markers import render_marker
from openaisle_perception.aruco import detect_markers, object_points, pose_matrix
from openaisle_perception.slot_analysis import SlotGeometry, analyse

K = np.array([[525.0, 0, 320.0], [0, 525.0, 240.0], [0, 0, 1.0]])
SIZE = 0.08


def facing(rvec):
    """Compose a small rotation with the 180 degree flip that turns the marker towards the camera."""
    flip = cv2.Rodrigues(np.array([np.pi, 0.0, 0.0]))[0]
    return cv2.Rodrigues(cv2.Rodrigues(np.array(rvec, dtype=float))[0] @ flip)[0].flatten()


def synthetic_marker_image(marker_id, rvec, tvec):
    texture = render_marker("DICT_5X5_1000", marker_id)
    modules = 9  # 5 bits + 2 border + 2 quiet zone
    pixel = texture.shape[0] / modules
    src = np.array([[pixel, pixel], [texture.shape[1] - pixel, pixel], [texture.shape[1] - pixel, texture.shape[0] - pixel],
                    [pixel, texture.shape[0] - pixel]], dtype=np.float32)
    dst, _ = cv2.projectPoints(object_points(SIZE), np.array(rvec), np.array(tvec), K, np.zeros(5))
    homography = cv2.getPerspectiveTransform(src, dst.reshape(4, 2).astype(np.float32))
    return cv2.warpPerspective(texture, homography, (640, 480), borderValue=255)


@pytest.mark.parametrize("rvec,tvec", [([0.0, 0.0, 0.0], [0.0, 0.0, 0.45]),
                                       ([0.15, -0.35, 0.05], [0.03, -0.02, 0.6]),
                                       ([-0.25, 0.2, 1.2], [-0.05, 0.04, 0.8])])
def test_marker_pose_estimate_matches_ground_truth(rvec, tvec):
    rvec = facing(rvec)
    image = synthetic_marker_image(217, rvec, tvec)
    found = detect_markers(image, "DICT_5X5_1000", SIZE, K)
    assert [marker["id"] for marker in found] == [217]
    marker = found[0]
    # Documented bound: position error within 1 % of range on synthetic images.
    assert np.linalg.norm(marker["tvec"] - np.array(tvec)) < 0.01 * np.linalg.norm(tvec)
    truth = pose_matrix(rvec, tvec)[:3, :3]
    estimate = pose_matrix(marker["rvec"], marker["tvec"])[:3, :3]
    angle = np.degrees(np.arccos(np.clip((np.trace(truth.T @ estimate) - 1) / 2, -1, 1)))
    assert angle < 2.0 and marker["reprojection_error_px"] < 1.0


def raycast_depth(boxes, camera_from_marker):
    """Depth image of axis-aligned boxes given in the marker frame."""
    rotation, translation = camera_from_marker[:3, :3], camera_from_marker[:3, 3]
    origin = -rotation.T @ translation
    rows, cols = np.mgrid[0:480, 0:640]
    rays_cam = np.stack([(cols - K[0, 2]) / K[0, 0], (rows - K[1, 2]) / K[1, 1], np.ones_like(cols, dtype=float)], -1)
    rays = rays_cam @ rotation  # rotation.T applied to each row vector
    depth = np.full(rays.shape[:2], np.inf)
    with np.errstate(divide="ignore", invalid="ignore"):
        for lo, hi in boxes:
            t0 = (np.array(lo) - origin) / rays
            t1 = (np.array(hi) - origin) / rays
            near = np.nanmax(np.minimum(t0, t1), axis=-1)
            far = np.nanmin(np.maximum(t0, t1), axis=-1)
            hit = (far >= near) & (near > 0)
            depth = np.where(hit & (near < depth), near, depth)
    depth[~np.isfinite(depth)] = 0.0
    return depth  # t equals the optical-axis depth because camera rays have z = 1


GEOMETRY = SlotGeometry(width_m=0.60, depth_m=0.45, clear_height_m=0.31)
SHELF = ((-0.40, 0.035, -0.45), (0.40, 0.055, 0.0))     # deck top at y = 0.055 (marker 5.5 cm below)
BACK = ((-0.40, 0.055, -0.47), (0.40, 0.40, -0.45))
CAMERA = np.array([[1, 0, 0, 0], [0, -1, 0, 0.20], [0, 0, -1, 0.55], [0, 0, 0, 1.0]])  # 20 cm above, 55 cm out


def can(x_centre):
    return ((x_centre - 0.033, 0.055, -0.03 - 0.066), (x_centre + 0.033, 0.055 + 0.115, -0.03))


def test_empty_slot_is_classified_empty():
    depth = raycast_depth([SHELF, BACK], CAMERA)
    result = analyse(depth, K, CAMERA, GEOMETRY, item_width_m=0.066, capacity=5, facing_gap_m=0.05)
    assert result["classification"] == "EMPTY" and result["confidence"] >= 0.9
    assert result["free_positions"] == 5


def test_stocked_slot_finds_items_and_free_positions():
    pitch = 0.066 + 0.05
    centres = [(i - 2) * pitch for i in (0, 1, 3)]  # five facings fit a 0.60 m slot
    depth = raycast_depth([SHELF, BACK, *[can(c) for c in centres]], CAMERA)
    result = analyse(depth, K, CAMERA, GEOMETRY, item_width_m=0.066, capacity=5, facing_gap_m=0.05)
    assert result["classification"] == "OCCUPIED"
    assert len(result["objects"]) == 3
    for obj, centre in zip(result["objects"], centres):
        assert abs(obj["center_v"] - (centre + 0.30)) < 0.01 and abs(obj["front_u"] - 0.03) < 0.01
    assert result["free_positions"] == 2


def test_one_item_in_a_wide_slot_is_occupied():
    depth = raycast_depth([SHELF, BACK, can(0.20)], CAMERA)
    result = analyse(depth, K, CAMERA, GEOMETRY, item_width_m=0.066, capacity=5, facing_gap_m=0.05)
    assert result["classification"] == "OCCUPIED" and len(result["objects"]) == 1
    assert abs(result["objects"][0]["center_v"] - 0.50) < 0.01


def test_items_are_separated_even_when_shelf_points_further_in_count_as_objects():
    # A raised strip at the back of the shelf would bridge the gaps between cans if counted.
    ridge = ((-0.28, 0.055, -0.40), (0.28, 0.085, -0.20))
    pitch = 0.066 + 0.05
    centres = [(i - 2) * pitch for i in range(5)]
    depth = raycast_depth([SHELF, BACK, ridge, *[can(c) for c in centres]], CAMERA)
    result = analyse(depth, K, CAMERA, GEOMETRY, item_width_m=0.066, capacity=5, facing_gap_m=0.05,
                     item_depth_m=0.066)
    assert len(result["objects"]) == 5
    assert all(abs(o["width"] - 0.066) < 0.015 for o in result["objects"])


def test_missing_depth_is_a_sensor_failure():
    result = analyse(np.zeros((480, 640)), K, CAMERA, GEOMETRY)
    assert result["classification"] == "SENSOR_FAILURE"
