import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from planning.utils.fixture_correction_paths import (
    blend_path_from_start,
    corrected_hover_pose,
    retarget_path_endpoint,
    transform_pose_by_board_delta,
    vertical_pose_path,
)


def test_five_cm_vertical_pose_path():
    grasp = np.eye(4)
    grasp[:3, 3] = [1.0, -2.0, 3.0]
    hover = corrected_hover_pose(grasp)
    poses = vertical_pose_path(hover, grasp)

    assert hover[2, 3] - grasp[2, 3] == pytest.approx(5.0)
    assert np.allclose([p[:2, 3] for p in poses], grasp[:2, 3])
    assert np.allclose([p[:3, :3] for p in poses], grasp[:3, :3])
    assert np.all(np.diff([p[2, 3] for p in poses]) < 0.0)


def test_vertical_pose_path_supports_nominal_five_mm_ik_knots():
    grasp = np.eye(4)
    hover = corrected_hover_pose(grasp)

    poses = vertical_pose_path(hover, grasp, max_step_cm=0.5)

    assert len(poses) == 11
    assert np.allclose(np.diff([p[2, 3] for p in poses]), -0.5)


def test_joint_path_join_helpers_have_exact_endpoints():
    incoming = np.array([[0.0, 0.0], [1.0, 1.0], [2.0, 2.0]])
    outgoing = np.array([[2.0, 2.0], [3.0, 3.0], [4.0, 4.0]])
    corrected = np.array([2.2, 1.8])

    retargeted = retarget_path_endpoint(incoming, corrected)
    blended = blend_path_from_start(outgoing, corrected)

    assert np.array_equal(retargeted[0], incoming[0])
    assert np.array_equal(retargeted[-1], corrected)
    assert np.array_equal(blended[0], corrected)
    assert np.array_equal(blended[-1], outgoing[-1])


def _apply_board_delta_reference(pos, ori, dx_cm, dy_cm, dyaw):
    """Reference formula, independent of transform_pose_by_board_delta's implementation --
    mirrors patch_motion_for_fixture_correction._apply_board_delta but for a full pose (R1.1)."""
    x, y, z = pos
    c, s = np.cos(dyaw), np.sin(dyaw)
    new_pos = np.array([c * x - s * y + dx_cm, s * x + c * y + dy_cm, z])
    rz = Rotation.from_euler('z', dyaw).as_matrix()
    new_ori = rz @ ori
    return new_pos, new_ori


def test_transform_pose_by_board_delta_matches_apply_board_delta_formula():
    rng = np.random.default_rng(0)
    pose = np.eye(4)
    pose[:3, 3] = rng.uniform(-20.0, 20.0, size=3)
    pose[:3, :3] = Rotation.from_euler('xyz', rng.uniform(-np.pi, np.pi, size=3)).as_matrix()
    dx_cm, dy_cm, dyaw = 3.5, -1.2, np.radians(12.0)

    transformed = transform_pose_by_board_delta(pose, dx_cm, dy_cm, dyaw)
    expected_pos, expected_ori = _apply_board_delta_reference(
        pose[:3, 3], pose[:3, :3], dx_cm, dy_cm, dyaw)

    assert np.allclose(transformed[:3, 3], expected_pos)
    assert np.allclose(transformed[:3, :3], expected_ori)


def test_transform_pose_by_board_delta_zero_correction_is_identity():
    rng = np.random.default_rng(1)
    pose = np.eye(4)
    pose[:3, 3] = rng.uniform(-20.0, 20.0, size=3)
    pose[:3, :3] = Rotation.from_euler('xyz', rng.uniform(-np.pi, np.pi, size=3)).as_matrix()

    transformed = transform_pose_by_board_delta(pose, 0.0, 0.0, 0.0)

    assert np.allclose(transformed, pose)


def test_transform_pose_by_board_delta_preserves_z():
    pose = np.eye(4)
    pose[:3, 3] = [1.0, 2.0, 7.5]

    transformed = transform_pose_by_board_delta(pose, 4.0, -3.0, np.radians(30.0))

    assert transformed[2, 3] == pytest.approx(7.5)
