import os
import sys

project_base_dir = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
sys.path.append(project_base_dir)

import argparse
import json
import numpy as np

from assets.transform import mat_to_pos_quat


def resolve_part_key(frame0, part_id):
    candidate_keys = [part_id, f'part{part_id}']
    for key in candidate_keys:
        if key in frame0:
            return key
    raise KeyError(f'Part key not found. Tried {candidate_keys}. Available keys: {list(frame0.keys())}')


def resolve_gripper_key(frame0, gripper_key=None):
    if gripper_key is not None:
        if gripper_key in frame0:
            return gripper_key
        raise KeyError(f'Provided gripper key "{gripper_key}" not in trajectory keys: {list(frame0.keys())}')

    keys = list(frame0.keys())

    preferred = [k for k in keys if k.endswith('_hand_move')]
    if len(preferred) > 0:
        return preferred[0]

    fallback = [k for k in keys if 'hand_move' in k]
    if len(fallback) > 0:
        return fallback[0]

    raise KeyError(
        'Unable to auto-detect gripper key. Please provide --gripper-key explicitly. '
        f'Available keys: {keys}'
    )


def relative_pose(T_world_part, T_world_gripper):
    T_part_gripper = np.linalg.inv(T_world_part) @ T_world_gripper
    pos, quat = mat_to_pos_quat(T_part_gripper)
    return T_part_gripper, pos, quat


def main():
    parser = argparse.ArgumentParser(description='Get gripper pose relative to a selected part from traj.npy')
    parser.add_argument('--traj-path', type=str, required=True, help='Path to traj.npy')
    parser.add_argument('--part-id', type=str, required=True, help='Part id, e.g. 0 or part0')
    parser.add_argument('--gripper-key', type=str, default=None, help='Optional explicit gripper key in trajectory dict')
    parser.add_argument('--frame', type=int, default=None, help='Single frame index. If omitted, prints a range or summary.')
    parser.add_argument('--start', type=int, default=0, help='Start frame index (inclusive) when --frame is not set')
    parser.add_argument('--end', type=int, default=None, help='End frame index (exclusive) when --frame is not set')
    parser.add_argument('--summary', action='store_true', help='Print summary stats over selected frames')
    args = parser.parse_args()

    if not os.path.exists(args.traj_path):
        raise FileNotFoundError(f'Trajectory file not found: {args.traj_path}')

    traj = np.load(args.traj_path, allow_pickle=True)
    if len(traj) == 0:
        raise ValueError('Trajectory is empty')

    frame0 = traj[0]
    part_key = resolve_part_key(frame0, args.part_id)
    gripper_key = resolve_gripper_key(frame0, args.gripper_key)

    if args.frame is not None:
        frame_idx = args.frame
        if frame_idx < 0 or frame_idx >= len(traj):
            raise IndexError(f'frame out of range: {frame_idx}, valid [0, {len(traj)-1}]')
        T_pg, pos, quat = relative_pose(traj[frame_idx][part_key], traj[frame_idx][gripper_key])
        out = {
            'traj_path': args.traj_path,
            'frame': frame_idx,
            'part_key': part_key,
            'gripper_key': gripper_key,
            'relative_pos_part_frame': pos.tolist(),
            'relative_quat_wxyz_part_frame': quat.tolist(),
            'relative_transform_part_to_gripper': T_pg.tolist(),
        }
        print(json.dumps(out, indent=2))
        return

    start = max(args.start, 0)
    end = len(traj) if args.end is None else min(args.end, len(traj))
    if start >= end:
        raise ValueError(f'Invalid frame range: start={start}, end={end}')

    rel_positions = []
    rel_quats = []
    for i in range(start, end):
        _, pos, quat = relative_pose(traj[i][part_key], traj[i][gripper_key])
        rel_positions.append(pos)
        rel_quats.append(quat)

    rel_positions = np.array(rel_positions)
    rel_quats = np.array(rel_quats)

    if args.summary:
        med = np.median(rel_positions, axis=0)
        drift = np.linalg.norm(rel_positions - med, axis=1)
        out = {
            'traj_path': args.traj_path,
            'frame_range': [start, end],
            'part_key': part_key,
            'gripper_key': gripper_key,
            'relative_pos_median_part_frame': med.tolist(),
            'relative_pos_drift_max': float(np.max(drift)),
            'relative_pos_drift_mean': float(np.mean(drift)),
            'first_relative_quat_wxyz': rel_quats[0].tolist(),
        }
        print(json.dumps(out, indent=2))
    else:
        rows = []
        for offset, i in enumerate(range(start, end)):
            rows.append({
                'frame': i,
                'relative_pos_part_frame': rel_positions[offset].tolist(),
                'relative_quat_wxyz_part_frame': rel_quats[offset].tolist(),
            })
        out = {
            'traj_path': args.traj_path,
            'frame_range': [start, end],
            'part_key': part_key,
            'gripper_key': gripper_key,
            'poses': rows,
        }
        print(json.dumps(out, indent=2))


if __name__ == '__main__':
    main()
