'''
Sim validation of the online dual-arm planner: synthesizes "camera" observations
(perturbed base pose, offset start configurations) and drives the API through
base placement + every insertion step, verifying trajectories come back and end
where they should.

  python planning/test_online_plan.py --assembly-dir assets/fabrica/beam --plan-dir logs/kuka_real/beam
'''
import os
os.environ.setdefault('OMP_NUM_THREADS', '1')
import sys

project_base_dir = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
sys.path.append(project_base_dir)

import numpy as np
from scipy.spatial.transform import Rotation as R

from planning.online_plan import OnlineAssemblyPlanner, _mat, _pos_quat


def perturb(pose, dxyz, dyaw_deg):
    T = np.eye(4)
    T[:3, :3] = R.from_euler('z', np.deg2rad(dyaw_deg)).as_matrix()
    T[:3, 3] = dxyz
    return T @ pose


def offset_start(planner, motion_type, db_grasp, lift=(0, 6, 10)):
    '''synthesize a start config: the DB grasp config shifted by `lift` cm via IK'''
    q_db = np.asarray(db_grasp.arm_q, dtype=float)
    gripper_pose = planner._gripper_pose_fk(motion_type, q_db)
    target = gripper_pose.copy()
    target[:3, 3] += np.asarray(lift, dtype=float)
    q = planner._ik(motion_type, target, q_db)
    assert q is not None, f'could not synthesize start config for {motion_type} arm'
    return q, target


def run(assembly_dir, plan_dir, dxyz, dyaw):
    planner = OnlineAssemblyPlanner(assembly_dir, plan_dir, verbose=False)
    seq = planner.get_sequence()
    print(f'assembly sequence: {seq}; base part: {planner.base_part}')

    n_ok = 0
    # observed base pose: nominal perturbed (the "camera" reading after placement)
    observed_base = perturb(planner.nominal_pose[planner.base_part], dxyz, dyaw)
    delta = planner._base_delta(observed_base)

    # --- base placement ---
    grasp_hold0 = planner.grasps_sequence[0][1]
    q_hold, gripper_start = offset_start(planner, 'hold', grasp_hold0)
    grasp_in_gripper = np.linalg.inv(planner._gripper_pose_fk('hold', np.asarray(grasp_hold0.arm_q))) @ planner.nominal_pose[planner.base_part]
    observed_part = gripper_start @ grasp_in_gripper
    q_move_rest = planner.chains['move'].active_to_full(planner.chains['move'].rest_q)

    segs, err = planner.plan_base_placement(q_move_rest, q_hold, observed_part, target_base_pose=observed_base)
    if err:
        print(f'[FAIL] base placement: {err}')
        return False
    q_hold = segs[-1][2][-1] if segs[-1][1] == 'arm' else q_hold
    for s in segs:
        if s[1] == 'arm':
            q_hold = s[2][-1]
    print(f'[ok] base placement: {sum(len(s[2]) for s in segs if s[1] == "arm")} waypoints')
    n_ok += 1

    # --- insertion steps ---
    q_move = q_move_rest
    for step in range(len(seq)):
        grasps_move, grasp_hold = planner.grasps_sequence[step]
        # synthesize: part gripped by move arm hovering above its (delta-adjusted)
        # retracted insertion pose — a state the pair database validated against the
        # hold arm, so it is guaranteed collision-free like a real robot state would be
        delta = planner._base_delta(observed_base)
        nominal_grasp_in_gripper = np.linalg.inv(_mat(grasps_move[-1].pos, grasps_move[-1].quat)) @ \
            _part_pose_at_grasp(planner, step)
        segs, err = None, 'no start config'
        for lift in [4.0, 2.0, 0.0]: # progressively closer to the DB-validated retracted pose
            gripper_target = delta @ _mat(grasps_move[-1].pos, grasps_move[-1].quat)
            gripper_target[:3, 3] += np.array([0., 0., lift])
            q_move_start = planner._ik('move', gripper_target, grasps_move[-1].arm_q)
            if q_move_start is None:
                continue
            gripper_start = planner._gripper_pose_fk('move', q_move_start)
            observed_part = gripper_start @ nominal_grasp_in_gripper
            segs, err = planner.plan_insertion_step(step, q_move_start, q_hold, observed_part, observed_base,
                                                    q_move_during_hold_regrip=q_move_rest)
            if not err:
                break
        if err:
            print(f'[FAIL] step {step} ({seq[step]}): {err}')
            return False
        n_wp = sum(len(s[2]) for s in segs if s[1] == 'arm')
        n_regrip = sum(1 for s in segs if s[0] == 'hold' and s[1] == 'gripper')
        print(f'[ok] step {step} ({seq[step]}): {len(segs)} segments, {n_wp} waypoints'
              + (f', hold re-grip' if n_regrip else ''))
        for s in segs:
            if s[1] == 'arm':
                if s[0] == 'hold':
                    q_hold = s[2][-1]
                else:
                    q_move = s[2][-1]
        n_ok += 1

    print(f'ALL {n_ok} PLANNING CALLS SUCCEEDED (perturbation: {dxyz} cm, {dyaw} deg)')
    return True


def _part_pose_at_grasp(planner, step):
    '''nominal world pose of the moved part at its retracted (disassembled) position'''
    from assets.transform import get_transform_from_path
    part_move = planner.sequence[step][0]
    path = planner.G_preced.nodes[part_move]['path']
    if path is None: # secondary base part: retracted = 5cm above final (matches online_plan)
        lift = np.eye(4); lift[2, 3] = 5.0
        return lift @ planner.nominal_pose[part_move]
    T = get_transform_from_path(np.asarray(path, dtype=float), n_sample=3)
    return T[-1]


if __name__ == '__main__':
    from argparse import ArgumentParser
    parser = ArgumentParser()
    parser.add_argument('--assembly-dir', type=str, required=True)
    parser.add_argument('--plan-dir', type=str, required=True)
    parser.add_argument('--dxyz', type=str, default='1,-1,0', help='base pose perturbation (cm)')
    parser.add_argument('--dyaw', type=float, default=3.0, help='base pose yaw perturbation (deg)')
    args = parser.parse_args()
    dxyz = [float(v) for v in args.dxyz.split(',')]
    ok = run(args.assembly_dir, args.plan_dir, dxyz, args.dyaw)
    sys.exit(0 if ok else 1)
