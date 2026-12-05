"""Calibration loading and per-marker PnP, independent of ROS."""

from collections import Counter
import json
import math
from pathlib import Path

import cv2
import numpy as np


def finite_array(value, shape, name):
    try:
        result = np.asarray(value, dtype=np.float64)
    except (TypeError, ValueError) as exc:
        raise ValueError(f'{name} must contain numbers') from exc
    if result.shape != shape or not np.all(np.isfinite(result)):
        raise ValueError(f'{name} must be a finite array with shape {shape}')
    return result


def load_calibration(path):
    """Read a 3x3 nested list, or an object with camera_matrix and dist_coeffs."""
    with Path(path).expanduser().open(encoding='utf-8') as calibration_file:
        data = json.load(calibration_file)
    if isinstance(data, dict):
        matrix = data.get('camera_matrix')
        distortion = data.get('dist_coeffs', [0.0] * 5)
    elif isinstance(data, list):
        matrix, distortion = data, [0.0] * 5
    else:
        raise ValueError('calibration must be a nested matrix or a JSON object')

    K = finite_array(matrix, (3, 3), 'camera_matrix')
    if K[0, 0] <= 0 or K[1, 1] <= 0:
        raise ValueError('camera_matrix focal lengths fx and fy must be positive')
    if not np.allclose(K[2], [0, 0, 1], atol=1e-12, rtol=0):
        raise ValueError('camera_matrix last row must be [0, 0, 1]')
    if not np.allclose([K[0, 1], K[1, 0]], 0, atol=1e-12, rtol=0):
        raise ValueError('camera_matrix must use the zero-skew OpenCV pinhole model')
    try:
        D = np.asarray(distortion, dtype=np.float64)
    except (TypeError, ValueError) as exc:
        raise ValueError('dist_coeffs must contain numbers') from exc
    if D.ndim != 1 or D.size not in (4, 5, 8, 12, 14) or not np.all(np.isfinite(D)):
        raise ValueError('dist_coeffs must be a finite list of 4, 5, 8, 12 or 14 numbers')
    return K, D


def validate_settings(marker_size_m, max_reprojection_error_px):
    if not math.isfinite(marker_size_m) or marker_size_m <= 0:
        raise ValueError('marker_size_m must be finite and positive')
    if not math.isfinite(max_reprojection_error_px) or max_reprojection_error_px <= 0:
        raise ValueError('max_reprojection_error_px must be finite and positive')


def solve_marker(corners, K, D, marker_size_m, max_reprojection_error_px=3.0):
    """Return T_camera_marker, or None if no physically valid fit passes the limit.

    T_camera_marker maps marker-frame points to camera-frame points. The marker
    origin is its centre; +x is right, +y is up, +z comes out of the printed face.
    """
    validate_settings(marker_size_m, max_reprojection_error_px)
    image_points = finite_array(corners, (4, 2), 'corners')
    half = marker_size_m / 2
    object_points = np.array([
        [-half, half, 0], [half, half, 0],
        [half, -half, 0], [-half, -half, 0],
    ], dtype=np.float64)

    try:
        count, rotations, translations, _ = cv2.solvePnPGeneric(
            object_points, image_points, K, D, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    except cv2.error:
        return None

    best, best_error = None, math.inf
    for index in range(int(count)):
        rvec, tvec = rotations[index], translations[index]
        if not np.all(np.isfinite(rvec)) or not np.all(np.isfinite(tvec)):
            continue
        rotation, _ = cv2.Rodrigues(rvec)
        translation = np.asarray(tvec).reshape(3)
        corners_camera = (rotation @ object_points.T).T + translation
        if np.any(corners_camera[:, 2] <= 0):
            continue
        projected, _ = cv2.projectPoints(object_points, rvec, tvec, K, D)
        error = float(np.sqrt(np.mean(np.sum(
            (projected.reshape(4, 2) - image_points) ** 2, axis=1))))
        if math.isfinite(error) and error <= max_reprojection_error_px and error < best_error:
            best = np.eye(4)
            best[:3, :3], best[:3, 3] = rotation, translation
            best_error = error
    return best


def transform_detections(data, K, D, marker_size_m, max_reprojection_error_px=3.0):
    """Convert one detector JSON object into one frame of ID/stamp/4x4 transforms."""
    validate_settings(marker_size_m, max_reprojection_error_px)
    if not isinstance(data, dict):
        raise ValueError('detection message must be a JSON object')
    timestamp = data.get('ros_timestamp_ns')
    if type(timestamp) is not int or timestamp < 0:
        raise ValueError('ros_timestamp_ns must be a nonnegative integer')
    frame_id = data.get('frame_id')
    if not isinstance(frame_id, str):
        raise ValueError('frame_id must be a string')
    camera_timestamp = data.get('camera_timestamp_ms')
    if camera_timestamp is not None and (
            type(camera_timestamp) not in (int, float) or not math.isfinite(camera_timestamp)):
        raise ValueError('camera_timestamp_ms must be a finite number or null')
    markers = data.get('markers')
    if not isinstance(markers, list):
        raise ValueError('markers must be a list')

    for marker in markers:
        if not isinstance(marker, dict) or type(marker.get('id')) is not int or marker['id'] < 0:
            raise ValueError('each marker must have a nonnegative integer id')
    counts = Counter(marker['id'] for marker in markers)
    transforms = []
    for marker in sorted(markers, key=lambda item: item['id']):
        if counts[marker['id']] != 1:
            continue
        matrix = solve_marker(marker.get('corners'), K, D,
                              marker_size_m, max_reprojection_error_px)
        if matrix is not None:
            transforms.append({
                'id': marker['id'],
                'ros_timestamp_ns': timestamp,
                'T_camera_marker': matrix.tolist(),
            })
    return {
        'ros_timestamp_ns': timestamp,
        'ros_timestamp_sec': timestamp / 1e9,
        'camera_timestamp_ms': camera_timestamp,
        'frame_id': frame_id,
        'markers': transforms,
    }
