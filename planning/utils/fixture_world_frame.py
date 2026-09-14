"""Board-native (fixture-relative) frame <-> world / arm-base frame transforms for the live
fixture relocation feature (docs/live_fixture_relocation_implementation_plan.md, Deliverable 1).

Fabrica-pdz plans everything (fixture/pickup.json, fixture/markers.json, fixture.obj) in a
single "board-native" cm frame: the same frame planning/utils/fixture_markers.py's
add_aruco_markers_to_fixture writes marker corners/poses in, and the same one
planning/run_fixture_gen.py writes fixture/pickup.json entries in -- confirmed both are
expressed relative to the fixture mesh's own vertex frame, with no separate transform applied
in between.

This module gives the one rigid transform from that frame into the real KUKA cell's `world`
frame (and each arm's own base frame), re-deriving the formula the sibling `~/Fabrica` repo's
planning/utils/generate_plumbers_block_gz_assets.py::board_transform_matrix() /
pose_from_pickup() already use for the Gazebo-sim variant of this rig from
planning/robot/workcell.py (the actual KUKA-cell geometry) instead of hardcoding a second copy,
so a runtime assertion can catch it if the two ever drift apart again (this happened once
before -- see ~/Fabrica's handoff doc).

Frame chain (verified numerically against lbr_dual_arm.xacro, lines 100-124): `world` ==
`base_link` (identity fixed joint) sits at the midpoint between the two arm bases;
`lbr_one_link_0` (hold) is at (0,-0.42,0) m, `lbr_two_link_0` (move) at (0,0.42,0) m, both
identity rotation relative to `world`.
"""

import numpy as np
from scipy.spatial.transform import Rotation

from planning.robot.workcell import get_hold_arm_pos, get_move_arm_pos

CM_TO_M = 0.01
# same +90deg-about-Z convention as ~/Fabrica's BOARD_TO_GAZEBO_ROT: the board-native frame's
# +X/+Y axes are rotated 90deg about Z relative to world/arm-base +X/+Y.
_BOARD_TO_WORLD_ROT = Rotation.from_euler('z', 90, degrees=True)
_ARM_BASE_TOLERANCE_M = 1e-3


def board_to_world_transform(arm_type='kuka'):
    """4x4 transform (metres) mapping a board-native point given in cm, homogeneous -- i.e.
    apply directly to a raw [x,y,z] cm pickup.json / fixture.obj vertex -- to the `world` frame.

    Equivalent to ~/Fabrica's board_transform_matrix(), re-derived from workcell.py's arm-base
    positions instead of a second hardcoded copy of BOARD_MIDPOINT_CM.
    """
    move_pos_cm = get_move_arm_pos(arm_type)
    hold_pos_cm = get_hold_arm_pos(arm_type)
    board_midpoint_cm = np.array([0.0, move_pos_cm[1], 0.0])

    rot_mat = _BOARD_TO_WORLD_ROT.as_matrix()
    transform = np.eye(4)
    transform[:3, :3] = CM_TO_M * rot_mat
    transform[:3, 3] = -CM_TO_M * (rot_mat @ board_midpoint_cm)

    move_world = transform[:3, :3] @ move_pos_cm + transform[:3, 3]
    hold_world = transform[:3, :3] @ hold_pos_cm + transform[:3, 3]
    base_half_spacing_m = move_world[1]
    if (abs(move_world[0]) > _ARM_BASE_TOLERANCE_M
            or abs(hold_world[0]) > _ARM_BASE_TOLERANCE_M
            or abs(hold_world[1] + base_half_spacing_m) > _ARM_BASE_TOLERANCE_M):
        raise AssertionError(
            f'board_to_world_transform: expected move/hold arm bases at (0,+-Y,*) in world, got '
            f'move={move_world.tolist()}, hold={hold_world.tolist()} -- workcell.py and the '
            f'xacro frame convention have drifted apart'
        )
    return transform


def board_to_arm_base_transform(role, arm_type='kuka'):
    """4x4 transform (metres) mapping a board-native cm point directly to the given arm's own
    base frame (`lbr_one_link_0` for hold, `lbr_two_link_0` for move): board_to_world_transform
    with its translation re-centred on that arm's own base position (derived from workcell.py,
    not a hardcoded +-0.42 m -- see board_to_world_transform's own assertion for why that
    matters)."""
    if role not in ('hold', 'move'):
        raise ValueError(f'role must be "hold" or "move", got {role!r}')
    transform = board_to_world_transform(arm_type).copy()
    arm_pos_cm = get_hold_arm_pos(arm_type) if role == 'hold' else get_move_arm_pos(arm_type)
    arm_base_in_world_m = transform[:3, :3] @ arm_pos_cm + transform[:3, 3]
    transform[:3, 3] = transform[:3, 3] - arm_base_in_world_m
    return transform


def world_delta_to_board_delta(dx_m, dy_m, dyaw):
    """Convert a small SE(2) delta expressed in `world` (metres, radians) into the equivalent
    delta in the board-native cm frame: rotate (dx_m, dy_m) by the inverse of
    board_to_world_transform's rotation and convert to cm; dyaw passes through unchanged since a
    pure-Z rotation is invariant under a pure-Z-axis frame rotation."""
    transform = board_to_world_transform()
    rot_mat = transform[:3, :3] / CM_TO_M  # undo the cm->m bake-in, leaving the pure rotation
    delta_world_m = np.array([dx_m, dy_m, 0.0])
    delta_board_cm = (rot_mat.T @ delta_world_m) / CM_TO_M
    return float(delta_board_cm[0]), float(delta_board_cm[1]), float(dyaw)
