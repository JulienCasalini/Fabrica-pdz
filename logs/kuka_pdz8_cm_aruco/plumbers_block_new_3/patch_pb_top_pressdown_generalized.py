"""Hardcode an additional press-down offset for the Pb_top (ID 3) insertion, on top of
whatever motion.pkl/commands.pkl currently hold (generalized from
Fabrica-pdz/logs/kuka_pdz8_cm_aruco/plumbers_block_new_3/patch_pb_top_pressdown_5mm.py).

motion.pkl step 12 is ['move','arm', path(30,7), '3', 'assembly'] -- a pure world -Z
descent. This re-solves each of the 30 waypoints with an added world-frame z offset that
ramps linearly 0 -> -PRESS_DOWN_CM across the segment, so the approach start is unchanged
and the goal (seated) pose is exactly PRESS_DOWN_CM lower than it currently is. Orientation
per waypoint is held at the current-waypoint FK orientation. commands.pkl entry 11 (the
single ID-3 assembly goal config) is retargeted to the new deeper endpoint the same way.

Run: conda run -n fabrica-kuka-pdz8 python patch_pb_top_pressdown.py <plan_dir> <press_down_cm> [--write]
"""
import argparse
import os
import pickle
import shutil
import sys

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.append('/home/pdzuser/Fabrica-pdz')
from planning.robot.util_arm import get_arm_chain
from planning.robot.ik.inverse_kinematics import inverse_kinematic_optimization

ASSEMBLY_STEP_INDEX = 12
CMD_ASSEMBLY_INDEX = 11
POS_TOL_CM = 1e-3
ROT_TOL = 1e-4


def solve(chain, target_pos, target_ori, seed_active, bounds):
    target = np.eye(4)
    target[:3, :3], target[:3, 3] = target_ori, target_pos
    q_full, _ = inverse_kinematic_optimization(
        chain, target, starting_nodes_angles=chain.active_to_full(seed_active),
        orientation_mode='all', optimizer='least_squares', regularization_parameter=1.0)
    q_active = np.asarray(chain.active_from_full(q_full), dtype=float)
    eps, damping = 1e-5, 0.03
    for _ in range(8):
        fk = chain.forward_kinematics(chain.active_to_full(q_active))
        rot = Rotation.from_matrix(target_ori @ fk[:3, :3].T).as_rotvec()
        err = np.r_[target_pos - fk[:3, 3], 10.0 * rot]
        if np.linalg.norm(err) < 1e-7:
            break
        jac = np.empty((6, len(q_active)))
        for j in range(len(q_active)):
            qe = q_active.copy()
            qe[j] = min(bounds[j, 1], qe[j] + eps)
            fke = chain.forward_kinematics(chain.active_to_full(qe))
            rote = Rotation.from_matrix(target_ori @ fke[:3, :3].T).as_rotvec()
            erre = np.r_[target_pos - fke[:3, 3], 10.0 * rote]
            jac[:, j] = (erre - err) / eps
        dq = -jac.T @ np.linalg.solve(jac @ jac.T + damping ** 2 * np.eye(6), err)
        q_active = np.clip(q_active + dq, bounds[:, 0], bounds[:, 1])
    return q_active


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('plan_dir')
    ap.add_argument('press_down_cm', type=float)
    ap.add_argument('--write', action='store_true')
    args = ap.parse_args()
    press_down_cm = args.press_down_cm

    mp = os.path.join(args.plan_dir, 'motion.pkl')
    cp = os.path.join(args.plan_dir, 'commands.pkl')
    motion = pickle.load(open(mp, 'rb'))
    commands = pickle.load(open(cp, 'rb'))

    chain = get_arm_chain('kuka', 'move')
    bounds = np.asarray(chain.get_active_link_bounds(), dtype=float)

    step = motion[ASSEMBLY_STEP_INDEX]
    assert step[1] == 'arm' and step[3] == '3' and step[4] == 'assembly', step[:2] + step[3:]
    path = np.asarray(step[2], dtype=float)
    n = len(path)
    print(f'ID-3 assembly segment: {n} waypoints, pressing down an additional {press_down_cm} cm')

    nominal_fk = [chain.forward_kinematics(chain.active_to_full(q)) for q in path]
    old_goal = nominal_fk[-1][:3, 3]

    new_path = []
    seed = path[0].copy()
    max_dev = 0.0
    for i, q in enumerate(path):
        alpha = i / (n - 1)
        tgt_pos = nominal_fk[i][:3, 3] + np.array([0.0, 0.0, -press_down_cm * alpha])
        tgt_ori = nominal_fk[i][:3, :3]
        q_new = solve(chain, tgt_pos, tgt_ori, seed, bounds)
        fk = chain.forward_kinematics(chain.active_to_full(q_new))
        pos_err = np.linalg.norm(fk[:3, 3] - tgt_pos)
        rot_err = 1.0 - np.trace(fk[:3, :3].T @ tgt_ori) / 3.0
        in_b = np.all(q_new >= bounds[:, 0] - 1e-6) and np.all(q_new <= bounds[:, 1] + 1e-6)
        assert pos_err < POS_TOL_CM and rot_err < ROT_TOL and in_b, (i, pos_err, rot_err, in_b)
        max_dev = max(max_dev, float(np.max(np.abs(q_new - q))))
        new_path.append(q_new)
        seed = q_new.copy()

    new_path = np.asarray(new_path)
    new_goal = chain.forward_kinematics(chain.active_to_full(new_path[-1]))[:3, 3]
    start_shift = chain.forward_kinematics(chain.active_to_full(new_path[0]))[:3, 3] - nominal_fk[0][:3, 3]

    print(f'old goal xyz (cm): {np.round(old_goal, 5)}')
    print(f'new goal xyz (cm): {np.round(new_goal, 5)}')
    print(f'goal delta (mm):   {np.round((new_goal - old_goal) * 10.0, 4)}')
    print(f'start shift (mm):  {np.round(start_shift * 10.0, 6)}')
    print(f'max |dq| any wp vs nominal (rad): {max_dev:.5f}  ({np.degrees(max_dev):.3f} deg)')

    cstep = commands[CMD_ASSEMBLY_INDEX]
    assert cstep[1] == 'arm' and cstep[3] == '3' and cstep[4] == 'assembly', cstep
    old_cmd_q = np.asarray(cstep[2], dtype=float)
    cmd_fk = chain.forward_kinematics(chain.active_to_full(old_cmd_q))
    cmd_tgt_pos = cmd_fk[:3, 3] + np.array([0.0, 0.0, -press_down_cm])
    new_cmd_arr = solve(chain, cmd_tgt_pos, cmd_fk[:3, :3], old_cmd_q, bounds)
    cmd_fk_new = chain.forward_kinematics(chain.active_to_full(new_cmd_arr))
    cmd_pos_err = np.linalg.norm(cmd_fk_new[:3, 3] - cmd_tgt_pos)
    cmd_rot_err = 1.0 - np.trace(cmd_fk_new[:3, :3].T @ cmd_fk[:3, :3]) / 3.0
    assert cmd_pos_err < POS_TOL_CM and cmd_rot_err < ROT_TOL, (cmd_pos_err, cmd_rot_err)
    print(f'commands[{CMD_ASSEMBLY_INDEX}] goal delta (mm): '
          f'{np.round((cmd_fk_new[:3, 3] - cmd_fk[:3, 3]) * 10.0, 4)}  '
          f'max|dq| {np.max(np.abs(new_cmd_arr - old_cmd_q)):.5f} rad')
    new_cmd_q = new_cmd_arr.tolist()

    if args.write:
        tag = f'{press_down_cm:g}cm'.replace('.', 'p').replace('-', 'neg')
        for f in (mp, cp):
            bak = f + f'.prepressdown_{tag}_bak'
            if not os.path.exists(bak):
                shutil.copy2(f, bak)
        step[2] = [wp.tolist() for wp in new_path]
        motion[ASSEMBLY_STEP_INDEX] = step
        cstep[2] = new_cmd_q
        commands[CMD_ASSEMBLY_INDEX] = cstep
        pickle.dump(motion, open(mp, 'wb'))
        pickle.dump(commands, open(cp, 'wb'))
        print(f'WROTE {mp} and {cp} (backups *.prepressdown_{tag}_bak)')
    else:
        print('dry run -- pass --write to apply')


if __name__ == '__main__':
    main()
