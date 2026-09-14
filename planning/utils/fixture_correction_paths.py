"""Pure trajectory helpers for online fixture correction."""

from __future__ import annotations

import numpy as np


HOVER_HEIGHT_CM = 5.0
VERTICAL_STEP_CM = 0.10


def corrected_hover_pose(corrected_grasp_pose: np.ndarray,
                         height_cm: float = HOVER_HEIGHT_CM) -> np.ndarray:
    hover = np.asarray(corrected_grasp_pose, dtype=float).copy()
    hover[2, 3] += height_cm
    return hover


def vertical_pose_path(hover_pose: np.ndarray, grasp_pose: np.ndarray,
                       max_step_cm: float = VERTICAL_STEP_CM) -> list[np.ndarray]:
    hover, grasp = np.asarray(hover_pose, dtype=float), np.asarray(grasp_pose, dtype=float)
    if not np.allclose(hover[:2, 3], grasp[:2, 3], atol=1e-9):
        raise ValueError("hover and grasp XY differ")
    if not np.allclose(hover[:3, :3], grasp[:3, :3], atol=1e-9):
        raise ValueError("hover and grasp orientations differ")
    distance = float(hover[2, 3] - grasp[2, 3])
    if distance <= 0:
        raise ValueError("hover must be above grasp")
    count = max(int(np.ceil(distance / max_step_cm)), 1)
    result = []
    for alpha in np.linspace(0.0, 1.0, count + 1):
        pose = hover.copy()
        pose[2, 3] = (1.0 - alpha) * hover[2, 3] + alpha * grasp[2, 3]
        result.append(pose)
    return result


def retarget_path_endpoint(path: np.ndarray, corrected_endpoint: np.ndarray) -> np.ndarray:
    path = np.asarray(path, dtype=float)
    if path.ndim != 2 or len(path) == 0:
        raise ValueError("path must be a non-empty (N, J) array")
    delta = np.asarray(corrected_endpoint, dtype=float) - path[-1]
    ramp = np.linspace(0.0, 1.0, len(path))[:, None]
    return path + ramp * delta


def blend_path_from_start(path: np.ndarray, corrected_start: np.ndarray) -> np.ndarray:
    path = np.asarray(path, dtype=float)
    if path.ndim != 2 or len(path) == 0:
        raise ValueError("path must be a non-empty (N, J) array")
    delta = np.asarray(corrected_start, dtype=float) - path[0]
    ramp = np.linspace(1.0, 0.0, len(path))[:, None]
    return path + ramp * delta


def transform_pose_by_board_delta(pose: np.ndarray, dx_cm: float, dy_cm: float,
                                  dyaw: float) -> np.ndarray:
    """Apply the same board-native SE(2) fixture correction used for grasp/hover targets
    (patch_motion_for_fixture_correction._apply_board_delta) directly to a 4x4 Cartesian pose:
    planar translation + yaw about Z applied to both position and orientation. Z is unchanged
    (SE(2), not SE(3)) -- matches _apply_board_delta's (x, y, z, rx, ry, rz) formula exactly."""
    pose = np.asarray(pose, dtype=float)
    x, y, z = pose[:3, 3]
    c, s = np.cos(dyaw), np.sin(dyaw)
    new_pose = pose.copy()
    new_pose[0, 3] = c * x - s * y + dx_cm
    new_pose[1, 3] = s * x + c * y + dy_cm
    new_pose[2, 3] = z
    rz = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    new_pose[:3, :3] = rz @ pose[:3, :3]
    return new_pose
