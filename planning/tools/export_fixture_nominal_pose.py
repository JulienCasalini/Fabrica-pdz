"""CLI: export a fixture's nominal (as-planned) pose in world / arm-base frames.
docs/live_fixture_relocation_implementation_plan.md, Deliverable 2.

Reads fixture/markers.json for the given --log-dir (produced by
planning/run_fixture_gen.py --markers aruco via planning/utils/fixture_markers.py) and applies
fixture_world_frame's board-native -> world/arm-base transforms to the board origin and every
ArUco marker's T_fixture_marker_m, writing fixture/nominal_world_pose.json.

This is the only artifact the separate, ROS-based fixture-relocation-scan package reads from
Fabrica-pdz: it builds a cv2.aruco.Board from this file's opencv.board_ids/board_obj_points_m
(marker geometry, still in the fixture-local frame, copied through unchanged from
markers.json['opencv']) and locates the live board relative to the *nominal* poses recorded
here.

Run in the fabrica-kuka-pdz8 conda env:
    conda run -n fabrica-kuka-pdz8 python -m planning.tools.export_fixture_nominal_pose \\
        --log-dir logs/kuka_pdz8_cm_aruco/plumbers_block_new_3
"""

import argparse
import json
import os
import sys

project_base_dir = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..'))
sys.path.append(project_base_dir)

import numpy as np

from assets.transform import mat_to_pos_quat
from planning.utils.fixture_world_frame import board_to_world_transform, board_to_arm_base_transform, CM_TO_M

# frame name -> board_to_<frame> transform factory
FRAME_TRANSFORMS = {
    'world': lambda: board_to_world_transform(),
    'lbr_one_link_0': lambda: board_to_arm_base_transform('hold'),  # hold arm
    'lbr_two_link_0': lambda: board_to_arm_base_transform('move'),  # move arm
}


def _pose_in_frame(rot_board_to_frame, trans_board_to_frame_m, T_board_native_m):
    """Compose the board-native -> frame SE(3) map (pure rotation + translation, metres) with a
    pose T_board_native_m already expressed in the board-native frame in metres."""
    T = np.eye(4)
    T[:3, :3] = rot_board_to_frame
    T[:3, 3] = trans_board_to_frame_m
    T_frame = T @ T_board_native_m
    pos, quat_wxyz = mat_to_pos_quat(T_frame)
    return {'position_m': pos.tolist(), 'quaternion_wxyz': quat_wxyz.tolist()}


def export_fixture_nominal_pose(log_dir, out_path=None):
    markers_path = os.path.join(log_dir, 'fixture', 'markers.json')
    with open(markers_path, 'r') as fp:
        markers_meta = json.load(fp)

    # (pure rotation, translation_m) per frame -- board_to_*_transform's rotation block is
    # CM_TO_M-scaled for direct use on raw cm points; undo that here since T_fixture_marker_m
    # (and the board origin) are composed as ordinary metre-valued SE(3) poses.
    frame_maps = {}
    for frame_name, transform_fn in FRAME_TRANSFORMS.items():
        T_board_to_frame = transform_fn()
        frame_maps[frame_name] = (T_board_to_frame[:3, :3] / CM_TO_M, T_board_to_frame[:3, 3])

    board_origin_local = np.eye(4)  # board-native origin, identity pose, metres
    board_origin = {
        frame_name: _pose_in_frame(rot, trans, board_origin_local)
        for frame_name, (rot, trans) in frame_maps.items()
    }

    markers_out = []
    for marker in markers_meta.get('markers', []):
        T_fixture_marker_m = np.array(marker['T_fixture_marker_m'])
        marker_out = {'id': marker['id'], 'size_m': marker['size_m']}
        for frame_name, (rot, trans) in frame_maps.items():
            marker_out[frame_name] = _pose_in_frame(rot, trans, T_fixture_marker_m)
        markers_out.append(marker_out)

    output = {
        'source_markers_json': os.path.relpath(markers_path, log_dir),
        'dictionary': markers_meta.get('dictionary'),
        'board_ids': markers_meta.get('board_ids', []),
        'board_origin': board_origin,
        'markers': markers_out,
        # copied through unchanged: marker geometry in the fixture-local frame, still needed to
        # build the cv2.aruco.Board -- the scan package must not recompute or rescale these.
        'opencv': markers_meta.get('opencv'),
    }

    out_path = out_path or os.path.join(log_dir, 'fixture', 'nominal_world_pose.json')
    with open(out_path, 'w') as fp:
        json.dump(output, fp, indent=2)
    return out_path


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--log-dir', type=str, required=True)
    args = parser.parse_args()
    out_path = export_fixture_nominal_pose(args.log_dir)
    print(f'[export_fixture_nominal_pose] wrote {out_path}')


if __name__ == '__main__':
    main()
