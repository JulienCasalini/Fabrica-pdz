"""Plan-only MoveIt/RViz review of ranked corrected-pickup IK configurations.

This tool never calls an execution action.  It writes a hash-bound JSON selection that the
patcher revalidates before producing a corrected motion.pkl.
"""

import argparse
import json
import os
import sys
import time

import numpy as np

from planning.patch_motion_for_fixture_correction import discover_corrected_pickup_candidates
from planning.utils.pickup_candidate_review import review_candidates


def _scan_root():
    return os.environ.get('FIXTURE_RELOCATION_SCAN_DIR',
                          os.path.expanduser('~/fixture-relocation-scan'))


def _read_decisions(path):
    if path is None:
        return None
    with open(path, 'r', encoding='utf-8') as fp:
        decisions = json.load(fp)
    if not isinstance(decisions, list) or any(x not in ('accept', 'reject') for x in decisions):
        raise ValueError('--decisions must be a JSON array containing only accept/reject')
    return iter(decisions)


def _publish_path(client, role, path, start_q, other_arm_q):
    """Publish a DisplayTrajectory only; this is deliberately not execute_path()."""
    from builtin_interfaces.msg import Duration
    from moveit_msgs.msg import DisplayTrajectory, RobotState, RobotTrajectory
    from sensor_msgs.msg import JointState
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
    from fixture_scan import robot_defs
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

    jt = JointTrajectory(joint_names=robot_defs.joint_names(role))
    for i, q in enumerate(np.asarray(path, dtype=float)):
        pt = JointTrajectoryPoint(positions=[float(x) for x in q])
        t = 0.15 * i
        pt.time_from_start = Duration(sec=int(t), nanosec=int((t % 1.0) * 1e9))
        jt.points.append(pt)
    trajectory = RobotTrajectory(joint_trajectory=jt)
    other_role = robot_defs.OTHER_ROLE[role]
    start_names = robot_defs.joint_names(role) + robot_defs.joint_names(other_role)
    start_positions = ([float(x) for x in start_q]
                       + [float(x) for x in other_arm_q])
    # DisplayTrajectory does not automatically inherit omitted joints from the
    # planning request.  Explicitly seed both arms so RViz holds the idle arm at
    # its planned state instead of rendering it at the all-zero default.
    start = RobotState(joint_state=JointState(name=start_names,
                                                position=start_positions))
    start.is_diff = True
    msg = DisplayTrajectory(model_id=client.robot_name, trajectory_start=start, trajectory=[trajectory])
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pub = client.node.create_publisher(DisplayTrajectory,
                                       f'/{client.robot_name}/display_planned_path', qos)
    for _ in range(3):
        pub.publish(msg)
        time.sleep(0.15)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--log-dir', required=True)
    parser.add_argument('--assembly-dir', required=True)
    parser.add_argument('--correction', required=True)
    parser.add_argument('--out', required=True, help='fresh selection JSON to write after acceptance')
    parser.add_argument('--pickup', metavar='ROLE:PART',
                        help='review one pickup only, e.g. hold:2 (diagnostic; does not patch)')
    parser.add_argument('--decisions', help='offline test JSON, e.g. ["reject", "accept"]')
    parser.add_argument('--no-moveit', action='store_true',
                        help='exercise ranked accept/reject without ROS planning or RViz')
    parser.add_argument('--interactive', action='store_true',
                        help='prompt the operator y/n per candidate instead of auto-accepting '
                             'the top-ranked (first presentable) candidate for every pickup')
    parser.add_argument('--seed', type=int)
    args = parser.parse_args()
    if os.path.exists(args.out):
        raise FileExistsError(f'--out already exists: {args.out}')
    review = discover_corrected_pickup_candidates(args.log_dir, args.assembly_dir,
                                                  args.correction, seed=args.seed,
                                                  only_key=args.pickup)
    if args.pickup:
        if not review['pickups']:
            raise ValueError(f'--pickup {args.pickup!r} is not present in this plan')
    decision_iter = _read_decisions(args.decisions)
    client = None
    if not args.no_moveit:
        scan_root = _scan_root()
        if scan_root not in sys.path:
            sys.path.insert(0, scan_root)
        from fixture_scan.move_group_client import MoveGroupClient
        client = MoveGroupClient()
    approved = {}
    n_pickups = len(review['pickups'])
    try:
        for pickup_i, pickup in enumerate(review['pickups'], start=1):
            print(f"\n[review] pickup {pickup_i}/{n_pickups}: {pickup['key']}")
            candidates = pickup['candidates']
            if not candidates:
                raise RuntimeError(f"no FK-valid IK candidate for {pickup['key']}")
            role, start_q = pickup['role'], np.asarray(pickup['nominal_q_active'], dtype=float)
            def present(candidate):
                print(f"\n{pickup['key']} candidate score={candidate['score']:.3f} "
                      f"manip={candidate['inv_condition']} distance={candidate['wrapped_distance']:.3f} "
                      f"source={candidate['source']}[{candidate['seed_index']}]")
                print('  nominal q [deg]:', np.round(np.degrees(start_q), 2).tolist())
                print('  goal    q [deg]:', np.round(np.degrees(candidate['q_active']), 2).tolist())
                if client is not None:
                    try:
                        path = client.plan_joint_goal_chomp(
                            role, candidate['q_active'], start_q=start_q,
                            other_arm_q=pickup['other_arm_q_active'])
                    except RuntimeError as exc:
                        if 'CHOMP planning failed (MoveItErrorCode' not in str(exc):
                            raise
                        print(f'  MoveIt plan-only failed; skipping this candidate: {exc}')
                        return False
                    _publish_path(client, role, path, start_q,
                                  pickup['other_arm_q_active'])
                    print('  MoveIt plan-only trajectory published to RViz (no execution action sent).')
                return True
            def decide(_candidate, _rank):
                if decision_iter is not None:
                    try:
                        answer = next(decision_iter)
                    except StopIteration as exc:
                        raise RuntimeError('offline decision file ended before acceptance') from exc
                    print(f'  offline decision: {answer}')
                    return answer
                if not args.interactive:
                    print('  auto-accept (default; pass --interactive for a y/n prompt)')
                    return 'accept'
                while True:
                    answer = input('Accept this goal? [y]es / [n]ext candidate: ').strip().lower()
                    if answer in ('y', 'yes'):
                        return 'accept'
                    if answer in ('n', 'no'):
                        return 'reject'
                    print('Please answer y or n.')
            selected = review_candidates(candidates, present, decide)
            approved[pickup['key']] = selected
    finally:
        if client is not None:
            client.shutdown()
    output = {'schema_version': 1, 'source_motion_sha256': review['source_motion_sha256'],
              'approved_candidates': approved}
    with open(args.out, 'w', encoding='utf-8') as fp:
        json.dump(output, fp, indent=2)
        fp.write('\n')
    print(args.out)


if __name__ == '__main__':
    main()
