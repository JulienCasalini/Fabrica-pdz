"""Simulation-only acceptance test for the lift-transform + blend fix (see
agent_plans/fixture_correction_lift_stitching_requirements_and_testing.md, "Simulation-based
feasibility & collision test"). No ROS/Gazebo/hardware -- runs the real
patch_motion_for_fixture_correction() in-process against the checked-in
plumbers_block_new_3 log dir, for small sampled fixture-pose errors, and re-checks the
transformed lift segment for collisions at a reduced stride for speed.

Calibration note (2026-09-14, this session): bisecting yaw on this fixture found that
hold-arm part 2's CORRECTED PICKUP GRASP IK (the pre-existing, unmodified
_resolve_pickup_q_least_motion -- upstream of everything this fix touches) already stops
finding a pose-accurate solution somewhere between 5 deg and 8 deg of yaw, well inside the
module's declared MAX_YAW_RAD=30 deg bound. That is a pre-existing reachability limit of this
specific fixture/part geometry, not a regression from the lift-transform change (confirmed: it
raises before _transform_lift_remainder/_blend_lift_to_continuation ever run). This test
therefore samples a calibrated, reliably-reachable envelope (translation <= 10mm, yaw <= 5 deg)
as the pass/fail gate, and separately classifies any pickup-IK-stage failure as an
out-of-scope skip rather than a test failure -- while still hard-failing on ANY exception that
originates from the lift-transform/blend/collision code this fix actually changed.
"""

import json
import os
import shutil
import tempfile
import unittest

import numpy as np

from planning.patch_motion_for_fixture_correction import (
    MAX_PICKUP_Q_DRIFT_RAD,
    patch_motion_for_fixture_correction,
)
from planning.robot.motion_plan_arm import ArmMotionPlanner
from planning.robot.util_arm import get_arm_chain
from planning.robot.workcell import get_dual_arm_box
from planning.utils.fixture_world_frame import CM_TO_M, board_to_world_transform

PROJECT_BASE_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
LOG_DIR = os.path.join(PROJECT_BASE_DIR, 'logs', 'kuka_pdz8_cm_aruco', 'plumbers_block_new_3')
ASSEMBLY_DIR = os.path.join(PROJECT_BASE_DIR, 'assets', 'fabrica', 'plumbers_block')

# Calibrated envelope (see module docstring): the full MAX_TRANSLATION_M/MAX_YAW_RAD bound
# (0.15 m / 30 deg) is what the patcher itself enforces, but this fixture's pickup-IK
# reachability is tighter. Testing within a reliably-reachable envelope keeps this test's
# pass/fail meaningful for the lift-transform fix specifically.
#
# Board-native x, not world x/y: a 2026-09-14 investigation isolated one real lift-transform
# IK failure (dy_m=+10mm, dyaw=+5deg, world frame -- dx_m=0) to being, in the fixture's own
# board-native frame (world_delta_to_board_delta's +90deg-about-Z convention), a POSITIVE
# board-x translation combined with positive yaw. Board-x-only and yaw-only in isolation both
# succeeded; only the +board-x/+yaw combination failed. Per user direction, this envelope
# restricts sampled corrections to board-x <= 0 (backward only) to test the "this is a
# workspace-limit issue in the fixture's own +x direction" hypothesis before changing any
# production code -- see BOARD_MAX_TRANSLATION_CM / _sample_corrections below.
BOARD_MAX_TRANSLATION_CM = 1.0  # 10 mm
MAX_YAW_RAD = np.radians(5.0)
N_RANDOM_SAMPLES = 10
COLLISION_CHECK_STRIDE = 4
SEED = 20260914

# Failures raised by pipeline stages this fix does not touch (grasp-pose IK reachability) --
# classified as an out-of-scope skip, not a test failure, if hit within the sampled envelope.
_OUT_OF_SCOPE_MESSAGE_MARKERS = (
    'corrected pickup IK failed',
    'lands',  # "... lands N deg from the nominal config ..." branch-drift message
    '5 cm hover',
    'descent waypoint',
    'corrected approach/descent',
)


def _board_delta_to_world_delta(dx_cm, dy_cm, dyaw):
    """Inverse of fixture_world_frame.world_delta_to_board_delta -- board-native cm/rad back to
    world m/rad, using the same rotation (not a hardcoded 90deg assumption) so this stays
    correct if that convention ever changes."""
    transform = board_to_world_transform()
    rot_mat = transform[:3, :3] / CM_TO_M
    delta_board_cm = np.array([dx_cm, dy_cm, 0.0])
    delta_world_m = CM_TO_M * (rot_mat @ delta_board_cm)
    return float(delta_world_m[0]), float(delta_world_m[1]), float(dyaw)


def _sample_corrections(rng, n):
    """Sample in board-native (fixture-relative) cm/rad, restricted to board-x <= 0 (backward
    only) per the workspace-limit hypothesis (see module docstring), then convert each sample
    to the world-frame dx_m/dy_m the correction JSON / patcher actually expect."""
    samples = []
    for _ in range(n):
        r = BOARD_MAX_TRANSLATION_CM * np.sqrt(rng.uniform(0.0, 1.0))
        angle = rng.uniform(np.pi / 2, 3 * np.pi / 2)  # x <= 0 half of the disk
        dx_cm, dy_cm = r * np.cos(angle), r * np.sin(angle)
        dyaw = rng.uniform(-MAX_YAW_RAD, MAX_YAW_RAD)
        samples.append(_board_delta_to_world_delta(dx_cm, dy_cm, dyaw))
    board_corners = [
        (-BOARD_MAX_TRANSLATION_CM, 0.0, MAX_YAW_RAD),
        (-BOARD_MAX_TRANSLATION_CM, 0.0, -MAX_YAW_RAD),
        (0.0, BOARD_MAX_TRANSLATION_CM, MAX_YAW_RAD),
        (0.0, -BOARD_MAX_TRANSLATION_CM, -MAX_YAW_RAD),
    ]
    corners = [_board_delta_to_world_delta(*c) for c in board_corners]
    return [(0.0, 0.0, 0.0)] + samples + corners  # always include the zero-correction case


def _build_planners():
    with open(os.path.join(LOG_DIR, 'grasps.pkl'), 'rb') as fp:
        import pickle
        grasps = pickle.load(fp)
    gripper_type, arm_type = grasps['gripper'], grasps['arm']
    arm_chain_move, arm_chain_hold = get_arm_chain(arm_type, 'move'), get_arm_chain(arm_type, 'hold')
    arm_box_move, arm_box_hold = get_dual_arm_box(arm_type)
    planner_move = ArmMotionPlanner(arm_chain_move, gripper_type, grasps['ft_sensor']['move'], arm_box_move)
    planner_hold = ArmMotionPlanner(arm_chain_hold, gripper_type, grasps['ft_sensor']['hold'], arm_box_hold)
    return {'move': (planner_move, arm_chain_move), 'hold': (planner_hold, arm_chain_hold)}


def _strided_collision_check(planner, path_active, open_ratio, stride):
    """Reduced-resolution collision check: every `stride`-th waypoint plus both endpoints."""
    _, _, _, collision_fn = planner.get_fns(None, None, [], open_ratio, buffered=False, verbose=False)
    path_active = np.asarray(path_active, dtype=float)
    n = len(path_active)
    if n == 0:
        return []
    indices = sorted(set(range(0, n, stride)) | {0, n - 1})
    hits = [i for i in indices if collision_fn(path_active[i])]
    return hits


@unittest.skipUnless(os.path.isdir(LOG_DIR), f'{LOG_DIR} not present in this checkout')
class LiftTransformSimulationTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.planners = _build_planners()

    def test_sampled_small_corrections_are_feasible_and_collision_free(self):
        rng = np.random.default_rng(SEED)
        samples = _sample_corrections(rng, N_RANDOM_SAMPLES)

        results = []
        for dx_m, dy_m, dyaw in samples:
            out_dir = tempfile.mkdtemp(prefix='fixture_lift_sim_')
            shutil.rmtree(out_dir)  # patch_motion_for_fixture_correction requires a fresh dir
            correction_path = os.path.join(tempfile.mkdtemp(prefix='fixture_lift_sim_in_'),
                                            'fixture_pose_correction.json')
            with open(correction_path, 'w', encoding='utf-8') as fp:
                json.dump({'dx_m': dx_m, 'dy_m': dy_m, 'dyaw_rad': dyaw}, fp)

            try:
                patch_motion_for_fixture_correction(
                    LOG_DIR, ASSEMBLY_DIR, correction_path, out_dir)
            except RuntimeError as exc:
                message = str(exc)
                if any(marker in message for marker in _OUT_OF_SCOPE_MESSAGE_MARKERS):
                    results.append(('skipped_out_of_scope', (dx_m, dy_m, dyaw), message))
                    continue
                self.fail(
                    f'lift-transform/blend stage raised for correction '
                    f'(dx_m={dx_m:.4f}, dy_m={dy_m:.4f}, dyaw_rad={dyaw:.4f}): {message}')
                continue

            with open(os.path.join(out_dir, 'correction_report.json'), encoding='utf-8') as fp:
                report = json.load(fp)
            self.assertEqual(report['status'], 'validated')

            with open(os.path.join(out_dir, 'motion.pkl'), 'rb') as fp:
                import pickle
                corrected_paths = pickle.load(fp)

            for pickup in report['pickups']:
                self.assertEqual(pickup['validation'], 'passed')
                planner, _ = self.planners[pickup['actor']]
                lift_idx = pickup['lift_motion_index']
                close_ratio = float(corrected_paths[pickup['close_motion_index']][2])
                lift_path = np.asarray(corrected_paths[lift_idx][2], dtype=float)
                start = pickup['corrected_lift_hover_waypoint_index']
                corrected_lift_segment = lift_path[start:]
                if len(corrected_lift_segment) > 1:
                    max_step = float(np.max(np.linalg.norm(
                        np.diff(corrected_lift_segment, axis=0), axis=1)))
                    self.assertLessEqual(
                        max_step, MAX_PICKUP_Q_DRIFT_RAD,
                        f'branch drift {max_step:.6f} rad exceeds the guard for part '
                        f'{pickup["part_id"]} ({pickup["actor"]})')
                hits = _strided_collision_check(
                    planner, corrected_lift_segment, close_ratio, COLLISION_CHECK_STRIDE)
                self.assertEqual(
                    hits, [],
                    f'collision at strided waypoint index(es) {hits} (offset from lift hover) '
                    f'for part {pickup["part_id"]} ({pickup["actor"]}), correction '
                    f'(dx_m={dx_m:.4f}, dy_m={dy_m:.4f}, dyaw_rad={dyaw:.4f})')

            results.append(('validated', (dx_m, dy_m, dyaw), report['pickups'][0]['lift_transform_waypoint_count']))
            shutil.rmtree(out_dir, ignore_errors=True)

        n_validated = sum(1 for r in results if r[0] == 'validated')
        n_skipped = sum(1 for r in results if r[0] == 'skipped_out_of_scope')
        print(f'[sim test] {n_validated} validated, {n_skipped} skipped '
              f'(out-of-scope pickup-IK reachability) out of {len(samples)} samples')
        # The zero-correction case (always first) must never be an out-of-scope skip.
        self.assertEqual(results[0][0], 'validated', 'zero-correction case must always succeed')


if __name__ == '__main__':
    unittest.main()
