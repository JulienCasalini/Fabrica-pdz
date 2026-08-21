'''
Search a feasible assembly-center placement per assembly at the (real) kuka workcell.

For each candidate placement the tool translates the cached precedence paths
(so the expensive precedence stage runs only once per assembly), regenerates
grasps/pairs and runs sequence planning. The first feasible placement wins.

Usage:
  python planning/run_placement_sweep.py --assembly-dir assets/fabrica --log-dir logs/kuka_placement \
      --precedence-dir logs/kuka_batch --gripper robotiq-140 --num-proc 30
'''
import os
os.environ['OMP_NUM_THREADS'] = '1'
import sys
import json
import pickle
import shutil
import subprocess

project_base_dir = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
sys.path.append(project_base_dir)

import numpy as np


# candidate assembly centers (cm), ordered by preference; y is toward the workspace (negative)
DEFAULT_CANDIDATES = [
    (0.0, -15.0),  # validated planning default (25cm in front of the base line)
    (0.0, -20.0),
    (0.0, -10.0),
    (0.0, -25.0),
    (8.0, -15.0),
    (-8.0, -15.0),
    (0.0, -30.0),
    (8.0, -22.0),
    (-8.0, -22.0),
]


def translate_precedence(src_path, dst_path, delta):
    with open(src_path, 'rb') as f:
        G = pickle.load(f)
    delta = np.asarray(delta, dtype=float)
    for node in G.nodes:
        path = G.nodes[node].get('path')
        if path is None:
            continue
        path = np.array(path, dtype=float)
        path[:, :3] += delta
        G.nodes[node]['path'] = path
    for node in G.nodes:
        if 'com' in G.nodes[node] and G.nodes[node]['com'] is not None:
            G.nodes[node]['com'] = np.asarray(G.nodes[node]['com'], dtype=float) + delta
    for edge in G.edges:
        cps = G.edges[edge].get('contact_points')
        if cps is not None and len(cps) > 0:
            G.edges[edge]['contact_points'] = (np.asarray(cps, dtype=float) + delta).tolist()
    with open(dst_path, 'wb') as f:
        pickle.dump(G, f)


def run_candidate(assembly_dir, log_dir, precedence_src, center, old_center, gripper, num_proc, max_n_grasp):
    os.makedirs(log_dir, exist_ok=True)
    delta = np.array([center[0] - old_center[0], center[1] - old_center[1], 0.0])
    translate_precedence(os.path.join(precedence_src, 'precedence.pkl'), os.path.join(log_dir, 'precedence.pkl'), delta)
    contact_src = os.path.join(precedence_src, 'contact.pkl')
    if os.path.exists(contact_src):
        shutil.copy(contact_src, os.path.join(log_dir, 'contact.pkl'))
    with open(os.path.join(log_dir, 'stats.json'), 'w') as f:
        json.dump({'preced_plan': {'time': 0.0}}, f)

    env = dict(os.environ)
    env['FABRICA_KUKA_ASSEMBLY_CENTER'] = f'{center[0]},{center[1]}'
    common = dict(cwd=project_base_dir, env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    ret = subprocess.run([sys.executable, 'planning/run_grasp_arm_gen.py',
                          '--assembly-dir', assembly_dir, '--log-dir', log_dir,
                          '--num-proc', str(num_proc), '--max-n-grasp', str(max_n_grasp),
                          '--arm', 'kuka', '--gripper', gripper, '--ft-sensor', 'none'], **common)
    if ret.returncode != 0:
        return False
    ret = subprocess.run([sys.executable, 'planning/run_seq_plan.py',
                          '--assembly-dir', assembly_dir, '--log-dir', log_dir], **common)
    with open(os.path.join(log_dir, 'stats.json')) as f:
        stats = json.load(f)
    return bool(stats.get('grasp_gen', {}).get('success')) and bool(stats.get('seq_plan', {}).get('success'))


if __name__ == '__main__':
    from argparse import ArgumentParser
    parser = ArgumentParser()
    parser.add_argument('--assembly-dir', type=str, required=True, help='directory containing assembly subdirs')
    parser.add_argument('--log-dir', type=str, required=True)
    parser.add_argument('--precedence-dir', type=str, required=True, help='existing log dir with precedence.pkl per assembly')
    parser.add_argument('--gripper', type=str, default='robotiq-140')
    parser.add_argument('--num-proc', type=int, default=30)
    parser.add_argument('--max-n-grasp', type=int, default=100)
    parser.add_argument('--old-center', type=str, default='0,-15', help='assembly center the precedence was computed at')
    parser.add_argument('--assemblies', type=str, default=None, help='comma-separated subset')
    args = parser.parse_args()

    old_center = tuple(float(v) for v in args.old_center.split(','))
    assemblies = args.assemblies.split(',') if args.assemblies else sorted(
        d for d in os.listdir(args.assembly_dir) if os.path.isdir(os.path.join(args.assembly_dir, d)))

    results = {}
    for assembly in assemblies:
        assembly_dir = os.path.join(args.assembly_dir, assembly)
        precedence_src = os.path.join(args.precedence_dir, assembly)
        if not os.path.exists(os.path.join(precedence_src, 'precedence.pkl')):
            print(f'[sweep] {assembly}: no precedence found, skipping', flush=True)
            results[assembly] = None
            continue
        results[assembly] = None
        for center in DEFAULT_CANDIDATES:
            log_dir = os.path.join(args.log_dir, assembly, f'c_{center[0]:+.0f}_{center[1]:+.0f}')
            print(f'[sweep] {assembly} @ center {center} ...', flush=True)
            ok = run_candidate(assembly_dir, log_dir, precedence_src, center, old_center,
                               args.gripper, args.num_proc, args.max_n_grasp)
            print(f'[sweep] {assembly} @ center {center}: {"FEASIBLE" if ok else "infeasible"}', flush=True)
            if ok:
                results[assembly] = {'center': list(center), 'log_dir': log_dir, 'gripper': args.gripper}
                break
        with open(os.path.join(args.log_dir, 'placements.json'), 'w') as f:
            json.dump(results, f, indent=2)
    print('[sweep] done:', json.dumps(results, indent=2), flush=True)
