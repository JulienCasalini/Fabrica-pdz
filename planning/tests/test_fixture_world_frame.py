"""Plain-script checks for planning/utils/fixture_world_frame.py.

Run:  python -m planning.tests.test_fixture_world_frame
"""

import os
import sys

project_base_dir = os.path.abspath(
    os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..")
)
sys.path.append(project_base_dir)

import numpy as np

from planning.robot.workcell import get_hold_arm_pos, get_move_arm_pos
from planning.utils.fixture_world_frame import (
    CM_TO_M,
    board_to_arm_base_transform,
    board_to_world_transform,
    world_delta_to_board_delta,
)


def test_arm_bases_land_at_xacro_positions():
    """board_to_world_transform must map the workcell.py arm-base points to (0, +-0.42, *) in
    world, matching lbr_dual_arm.xacro's lbr_one_link_0 / lbr_two_link_0 (confirmed lines
    100-124: (0,-0.42,0) hold, (0,0.42,0) move)."""
    T = board_to_world_transform()
    move_world = T[:3, :3] @ get_move_arm_pos('kuka') + T[:3, 3]
    hold_world = T[:3, :3] @ get_hold_arm_pos('kuka') + T[:3, 3]
    assert abs(move_world[0]) < 1e-6 and abs(hold_world[0]) < 1e-6
    assert abs(move_world[1] - 0.42) < 1e-6, move_world
    assert abs(hold_world[1] + 0.42) < 1e-6, hold_world
    print(f'  world frame: move={move_world.round(4).tolist()}, hold={hold_world.round(4).tolist()}  OK')


def test_arm_base_transform_self_consistent():
    """board_to_arm_base_transform(role) must map that arm's own base position to the origin."""
    for role, pos_fn in (('hold', get_hold_arm_pos), ('move', get_move_arm_pos)):
        T = board_to_arm_base_transform(role)
        self_pos = T[:3, :3] @ pos_fn('kuka') + T[:3, 3]
        assert np.allclose(self_pos, 0.0, atol=1e-6), (role, self_pos)
        print(f'  {role} arm base frame: own base maps to {self_pos.round(8).tolist()}  OK')


def test_world_delta_to_board_delta_roundtrip():
    """A world-frame SE(2) delta converted to board-frame and back (via the same rotation)
    must recover the original translation; dyaw must pass through unchanged."""
    T = board_to_world_transform()
    rot = T[:3, :3] / CM_TO_M
    dx_m, dy_m, dyaw = 0.05, -0.03, 0.1
    dx_cm, dy_cm, dyaw_out = world_delta_to_board_delta(dx_m, dy_m, dyaw)
    assert dyaw_out == dyaw
    recovered_world_m = (rot @ np.array([dx_cm, dy_cm, 0.0])) * CM_TO_M
    assert np.allclose(recovered_world_m[:2], [dx_m, dy_m], atol=1e-9), recovered_world_m
    print(f'  world (0.05,-0.03) m -> board ({dx_cm:.3f},{dy_cm:.3f}) cm -> world roundtrip  OK')


def test_role_validation():
    try:
        board_to_arm_base_transform('nope')
        assert False, 'expected ValueError for an invalid role'
    except ValueError:
        pass
    print('  invalid role rejected  OK')


def main():
    for fn in (
        test_arm_bases_land_at_xacro_positions,
        test_arm_base_transform_self_consistent,
        test_world_delta_to_board_delta_roundtrip,
        test_role_validation,
    ):
        print(fn.__name__)
        fn()
    print('all fixture_world_frame checks passed')


if __name__ == '__main__':
    main()
