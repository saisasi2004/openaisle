"""ArUco detection and marker pose estimation (OpenCV 4.6 and newer APIs).

Poses use OpenCV's marker convention: origin at the marker centre, x to the
right and y up as seen from the front, z out of the marker towards the
viewer. ``marker_size_m`` is the black-border edge length.
"""

from __future__ import annotations

import cv2
import numpy as np


def _dictionary(name: str):
    return cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, name))


def _detect(gray, dictionary):
    if hasattr(cv2.aruco, "ArucoDetector"):
        params = cv2.aruco.DetectorParameters()
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        return cv2.aruco.ArucoDetector(dictionary, params).detectMarkers(gray)[:2]
    params = cv2.aruco.DetectorParameters_create()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    corners, ids, _ = cv2.aruco.detectMarkers(gray, dictionary, parameters=params)
    return corners, ids


def object_points(size: float) -> np.ndarray:
    h = size / 2
    return np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], dtype=np.float64)


def detect_markers(gray: np.ndarray, dictionary: str, marker_size_m: float, camera_matrix: np.ndarray,
                   distortion: np.ndarray | None = None) -> list[dict]:
    """Return [{id, rvec, tvec, corners, reprojection_error_px, distance_m}] for each marker."""
    distortion = np.zeros(5) if distortion is None else np.asarray(distortion, dtype=np.float64)
    corners, ids = _detect(gray, _dictionary(dictionary))
    results = []
    if ids is None:
        return results
    points = object_points(marker_size_m)
    for marker_corners, marker_id in zip(corners, ids.flatten()):
        image_points = marker_corners.reshape(4, 2).astype(np.float64)
        ok, rvec, tvec = cv2.solvePnP(points, image_points, camera_matrix, distortion, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        if not ok:
            continue
        projected, _ = cv2.projectPoints(points, rvec, tvec, camera_matrix, distortion)
        error = float(np.sqrt(np.mean(np.sum((projected.reshape(4, 2) - image_points) ** 2, axis=1))))
        results.append({"id": int(marker_id), "rvec": rvec.flatten(), "tvec": tvec.flatten(), "corners": image_points,
                        "reprojection_error_px": error, "distance_m": float(np.linalg.norm(tvec))})
    return results


def pose_matrix(rvec, tvec) -> np.ndarray:
    """4x4 transform from the marker frame to the camera frame."""
    matrix = np.eye(4)
    matrix[:3, :3] = cv2.Rodrigues(np.asarray(rvec, dtype=np.float64))[0]
    matrix[:3, 3] = np.asarray(tvec, dtype=np.float64)
    return matrix


def quaternion_from_matrix(matrix: np.ndarray) -> tuple[float, float, float, float]:
    """(x, y, z, w) from a rotation matrix."""
    m = matrix[:3, :3]
    trace = m[0, 0] + m[1, 1] + m[2, 2]
    if trace > 0:
        s = 0.5 / np.sqrt(trace + 1.0)
        return ((m[2, 1] - m[1, 2]) * s, (m[0, 2] - m[2, 0]) * s, (m[1, 0] - m[0, 1]) * s, 0.25 / s)
    i = int(np.argmax([m[0, 0], m[1, 1], m[2, 2]]))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = 2.0 * np.sqrt(1.0 + m[i, i] - m[j, j] - m[k, k])
    q = [0.0, 0.0, 0.0, 0.0]
    q[i] = 0.25 * s
    q[j] = (m[j, i] + m[i, j]) / s
    q[k] = (m[k, i] + m[i, k]) / s
    q[3] = (m[k, j] - m[j, k]) / s
    return tuple(q)
