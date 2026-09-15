"""Unit tests for the lift-transform + blend replacement of the old blend_path_from_start
seam (see agent_plans/fixture_correction_lift_stitching_improvement.md, Subtask 5).

Uses a simple LinearChain fake (active==full, position = q[:3] cm, orientation always
identity) so forward/inverse kinematics are exact and deterministic -- these tests exercise the
real numerical code in patch_motion_for_fixture_correction.py (_transform_lift_remainder,
_find_continuation_arm_motion), not a mocked version of it, except for the ikpy-backed
`inverse_kinematic_optimization` free function, which is patched to a pass-through so the
module's own (real) DLS projection does the actual solving.

`_blend_lift_to_continuation` itself now delegates the actual planning to
`ArmMotionPlanner.plan_path_with_grasp` (joint-space RRT-Connect + STOMP, empty scene) rather
than doing Cartesian-stepped IK in this file, so its tests mock that one call and check the
call shape (empty scene, close_ratio as the gripper aperture, no retract_start/retract_goal)
and the success/failure wrapping around it.
"""

import unittest
from unittest.mock import MagicMock, patch

import numpy as np

from planning.config import STOMP_ENABLED
from planning.patch_motion_for_fixture_correction import (
    _blend_lift_to_continuation,
    _continuation_candidate,
    _find_continuation_arm_motion,
    _transform_lift_remainder,
)


class LinearChain:
    """FK(q) = identity-orientation pose at position q[:3]; active == full (6-dim)."""

    def __init__(self, bound=1000.0):
        self._bound = bound

    def active_from_full(self, q):
        return np.asarray(q, dtype=float)

    def active_to_full(self, q):
        return np.asarray(q, dtype=float)

    def get_active_link_bounds(self):
        return np.array([[-self._bound, self._bound]] * 6)

    def forward_kinematics(self, q):
        q = np.asarray(q, dtype=float)
        pose = np.eye(4)
        pose[:3, 3] = q[:3]
        return pose


class ExactPositionPlanner:
    """inverse_kinematics(pos, ori, ...) returns the exact q with q[:3] = pos (matches
    LinearChain's FK exactly), mirroring how FakePlanner is used in
    test_fixture_correction_runtime.py but with a position-dependent result."""

    def inverse_kinematics(self, pos, ori, q_init=None, **kwargs):
        q = np.zeros(6)
        q[:3] = pos
        return q


class FindContinuationArmMotionTests(unittest.TestCase):
    def test_finds_next_matching_actor_and_body(self):
        paths = [
            ['hold', 'arm', [[0]], None, 'x'],
            ['move', 'arm', [[0]], None, 'x'],          # wrong actor, skipped
            ['hold', 'gripper', [[0]], None, 'x'],       # wrong body, skipped
            ['hold', 'arm', [[1, 2, 3]], None, 'transport'],  # match
        ]
        self.assertEqual(_find_continuation_arm_motion(paths, 0, 'hold'), 3)

    def test_raises_when_absent(self):
        paths = [['hold', 'arm', [[0]], None, 'x']]
        with self.assertRaises(LookupError):
            _find_continuation_arm_motion(paths, 0, 'hold')

    def test_search_starts_strictly_after_index(self):
        paths = [
            ['hold', 'arm', [[0]], None, 'x'],
            ['hold', 'arm', [[1]], None, 'x'],
        ]
        # after_idx == 1 (the only later match) -> nothing strictly after it
        with self.assertRaises(LookupError):
            _find_continuation_arm_motion(paths, 1, 'hold')


class TransformLiftRemainderTests(unittest.TestCase):
    def setUp(self):
        self.chain = LinearChain()
        self.planner = ExactPositionPlanner()

    def test_applies_se2_translation_and_seeds_from_corrected_hover(self):
        # original (nominal-fixture-frame) remainder: hover point then two waypoints going up
        remainder = np.array([
            [0.0, 0.0, 5.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, 6.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, 7.0, 0.0, 0.0, 0.0],
        ])
        seed_full = np.array([1.0, 2.0, 5.0, 0.0, 0.0, 0.0])  # already-corrected hover
        dx_cm, dy_cm, dyaw = 1.0, 2.0, 0.0

        result = _transform_lift_remainder(
            self.planner, self.chain, remainder, dx_cm, dy_cm, dyaw, seed_full,
            part_id='p1', motion_type='move')

        self.assertEqual(result.shape, (3, 6))
        np.testing.assert_allclose(result[0], seed_full)  # seeded, not re-solved (R1-adjacent)
        np.testing.assert_allclose(result[1][:3], [1.0, 2.0, 6.0])
        np.testing.assert_allclose(result[2][:3], [1.0, 2.0, 7.0])

    def test_zero_correction_reproduces_original_remainder_positions(self):
        remainder = np.array([
            [3.0, -1.0, 5.0, 0.0, 0.0, 0.0],
            [3.0, -1.0, 6.0, 0.0, 0.0, 0.0],
        ])
        seed_full = remainder[0].copy()

        result = _transform_lift_remainder(
            self.planner, self.chain, remainder, 0.0, 0.0, 0.0, seed_full,
            part_id='p1', motion_type='move')

        np.testing.assert_allclose(result[:, :3], remainder[:, :3], atol=1e-8)

    def test_seam_index_requires_untransformed_successor_to_also_clear_fixture(self):
        # Fixture footprint (already in the corrected frame): x in [1, 3], y in [-1, 1].
        fixture_hull_xy_corrected = np.array([[1.0, -1.0], [3.0, -1.0], [3.0, 1.0], [1.0, 1.0]])
        part_hull_local_xy = np.array([[-0.4, -0.4], [0.4, -0.4], [0.4, 0.4], [-0.4, 0.4]])
        gripper_to_part = np.eye(4)
        # remainder[1]=1cm, transformed by dx=5 -> 6cm: clears the fixture on its own, but the
        # UNTRANSFORMED nominal successor remainder[2]=2cm sits squarely inside [1, 3] -- exactly
        # the fixture-frame point this correction actually moved the fixture onto. Only
        # remainder[3]=8cm (successor of remainder[2]) is clear both ways.
        remainder = np.array([
            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            [2.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            [8.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        ])
        seed_full = np.array([5.0, 0.0, 0.0, 0.0, 0.0, 0.0])

        transformed, clear_i = _transform_lift_remainder(
            self.planner, self.chain, remainder, 5.0, 0.0, 0.0, seed_full,
            part_id='p1', motion_type='move', gripper_to_part=gripper_to_part,
            part_hull_local_xy=part_hull_local_xy,
            fixture_hull_xy_corrected=fixture_hull_xy_corrected, margin_cm=0.3)

        # Not index 1: remainder[2], the point that would be spliced in unchanged, is still
        # inside the fixture footprint even though the transformed waypoint at index 1 cleared.
        self.assertEqual(clear_i, 2)
        self.assertEqual(len(transformed), 3)  # solved[0]=seed, plus transformed[1], transformed[2]


class BlendLiftToContinuationTests(unittest.TestCase):
    def setUp(self):
        self.chain = LinearChain()

    def test_blend_success_converts_full_path_to_active_and_wires_empty_scene(self):
        start_full = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        continuation_q_full = np.array([1.0, 2.0, 3.0, 0.0, 0.0, 0.0])
        planned_full_path = [start_full, (start_full + continuation_q_full) / 2, continuation_q_full]
        planner = MagicMock()
        planner.plan_path_with_grasp.return_value = planned_full_path

        blend_active = _blend_lift_to_continuation(
            planner, self.chain, start_full, continuation_q_full, close_ratio=0.3,
            seed=7, target_idx=2, part_id='p1', motion_type='move')

        np.testing.assert_allclose(blend_active, np.asarray(planned_full_path))
        planner.plan_path_with_grasp.assert_called_once()
        args = planner.plan_path_with_grasp.call_args.args
        kwargs = planner.plan_path_with_grasp.call_args.kwargs
        np.testing.assert_allclose(args[0], start_full)
        np.testing.assert_allclose(args[1], continuation_q_full)
        self.assertIsNone(kwargs['move_pickup_mesh'])
        self.assertEqual(kwargs['still_meshes'], [])
        self.assertIsNone(kwargs['arm_chain_other'])
        self.assertEqual(kwargs['open_ratio'], 0.3)
        self.assertEqual(kwargs['optimize_singularity'], STOMP_ENABLED)
        self.assertNotIn('retract_start', kwargs)
        self.assertNotIn('retract_goal', kwargs)

    def test_blend_failure_raises_runtime_error_with_part_and_motion(self):
        start_full = np.zeros(6)
        continuation_q_full = np.array([1.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        planner = MagicMock()
        planner.plan_path_with_grasp.return_value = None

        with self.assertRaisesRegex(RuntimeError, r'part p1 \(move arm\)'):
            _blend_lift_to_continuation(
                planner, self.chain, start_full, continuation_q_full, close_ratio=0.3,
                seed=7, target_idx=2, part_id='p1', motion_type='move')

    def test_blend_rng_is_deterministic_in_seed_and_target_idx(self):
        start_full = np.zeros(6)
        continuation_q_full = np.array([1.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        planner = MagicMock()
        planner.plan_path_with_grasp.return_value = [start_full, continuation_q_full]

        _blend_lift_to_continuation(
            planner, self.chain, start_full, continuation_q_full, close_ratio=0.3,
            seed=7, target_idx=2, part_id='p1', motion_type='move')
        _blend_lift_to_continuation(
            planner, self.chain, start_full, continuation_q_full, close_ratio=0.3,
            seed=7, target_idx=2, part_id='p1', motion_type='move')

        rng_a = planner.plan_path_with_grasp.call_args_list[0].kwargs['optimize_rng']
        rng_b = planner.plan_path_with_grasp.call_args_list[1].kwargs['optimize_rng']
        self.assertEqual(rng_a.bit_generator.state, rng_b.bit_generator.state)


if __name__ == '__main__':
    unittest.main()
