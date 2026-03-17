import os
import sys

project_base_dir = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..'))
sys.path.append(project_base_dir)

import numpy as np
from itertools import combinations
from time import time
import trimesh

from assets.load import load_assembly_all_transformed
from assets.transform import get_transform_from_path
from utils.renderer import SimRenderer
from utils.parallel import parallel_execute
from planning.sequence.physics_planner import MultiPartPathPlanner, MultiPartStabilityPlanner, MultiPartNoForceStabilityPlanner, get_contact_graph, CONTACT_EPS


def get_R3_actions():
    actions = [
        np.array([0, 0, 1]), # +Z
        np.array([0, 0, -1]), # -Z
        np.array([1, 0, 0]), # +X
        np.array([-1, 0, 0]), # -X
        np.array([0, 1, 0]), # +Y
        np.array([0, -1, 0]), # -Y   
    ]
    return actions


def check_assemblable(asset_folder, assembly_dir, parts_fix, part_move, pose=None, save_sdf=False, debug=0, render=False, return_path=False, optimize_path=False, min_sep=None, adaptive_sample=False, force_mag=None):
    '''
    Check if certain parts are disassemblable
    '''
    kwargs = {}
    if force_mag is not None:
        kwargs['force_mag'] = force_mag
    planner = MultiPartPathPlanner(asset_folder, assembly_dir, parts_fix, part_move, pose=pose, save_sdf=save_sdf, adaptive_sample=adaptive_sample, **kwargs)

    actions = get_R3_actions()
    best_action = None
    best_path = None
    best_path_len = np.inf
    for action in actions:
        success, path = planner.check_success(action, return_path=True, min_sep=min_sep, max_path_len=best_path_len)
        if debug > 0:
            print(f'[check_assemblable] success: {success}, parts_fix: {parts_fix}, part_move: {part_move}, action: {action}, path_len: {len(path)}')
            if render:
                SimRenderer().replay(planner.sim)
        if success:
            if len(path) < best_path_len:
                best_path_len = len(path)
                best_path = path
                best_action = action

    if best_path is not None:
        best_path = np.array(best_path)
        if optimize_path: # optimize action based on the path found
            best_dirs = best_path[1:, :3] - best_path[:-1, :3]
            best_dirs = best_dirs[np.linalg.norm(best_dirs, axis=1) > 1e-6]
            opt_action = np.median(best_dirs / np.linalg.norm(best_dirs, axis=1)[:, None], axis=0)
            opt_action = opt_action / np.linalg.norm(opt_action)
            success, opt_path = planner.check_success(opt_action, return_path=True, min_sep=min_sep)
            if debug > 0:
                print(f'[check_assemblable] success: {success}, parts_fix: {parts_fix}, part_move: {part_move}, action (optimized): {opt_action}, path_len (optimized): {len(opt_path)}')
                if render:
                    SimRenderer().replay(planner.sim)
            if success:
                best_path_len = len(opt_path)
                best_path = opt_path
                best_action = opt_action
        best_path = np.array(best_path)

    if return_path:
        return best_action, best_path
    else:
        return best_action


def _check_assemblable_worker(asset_folder, assembly_dir, parts_fix, part_move, pose, save_sdf, optimize_path, min_sep, adaptive_sample, action, debug, render, force_mag=None):
    '''
    Worker process for check_assemblable_parallel
    '''
    kwargs = {}
    if force_mag is not None:
        kwargs['force_mag'] = force_mag
    planner = MultiPartPathPlanner(asset_folder, assembly_dir, parts_fix, part_move, pose=pose, save_sdf=save_sdf, adaptive_sample=adaptive_sample, **kwargs)
    success, path = planner.check_success(action, return_path=True, min_sep=min_sep)

    if debug > 0:
        print(f'[check_assemblable] success: {success}, parts_fix: {parts_fix}, part_move: {part_move}, action: {action}, path_len: {len(path)}')
        if render:
            SimRenderer().replay(planner.sim)
    
    if success:
        assert path is not None
        path = np.array(path)
        if optimize_path: # optimize action based on the path found
            dirs = path[1:, :3] - path[:-1, :3]
            dirs = dirs[np.linalg.norm(dirs, axis=1) > 1e-6]
            opt_action = np.median(dirs / np.linalg.norm(dirs, axis=1)[:, None], axis=0)
            opt_action = opt_action / np.linalg.norm(opt_action)
            success, opt_path = planner.check_success(opt_action, return_path=True, min_sep=min_sep)
            if debug > 0:
                print(f'[check_assemblable] success: {success}, parts_fix: {parts_fix}, part_move: {part_move}, action (optimized): {opt_action}, path_len (optimized): {len(opt_path)}')
                if render:
                    SimRenderer().replay(planner.sim)
            if success:
                path = opt_path
                action = opt_action
        path = np.array(path)

    return success, path, action


def check_assemblable_parallel(asset_folder, assembly_dir, parts_fix, part_move, num_proc, pose=None, save_sdf=False, debug=0, render=False, return_path=False, optimize_path=False, min_sep=None, adaptive_sample=False, force_mag=None):
    '''
    Parallel version of check_assemblable
    '''
    actions = get_R3_actions()
    if num_proc < len(actions):
        return check_assemblable(asset_folder, assembly_dir, parts_fix, part_move, pose=pose, save_sdf=save_sdf, debug=debug, render=render, return_path=return_path, optimize_path=optimize_path, min_sep=min_sep, adaptive_sample=adaptive_sample, force_mag=force_mag)
    
    best_action = None
    best_path = None
    best_path_len = np.inf

    worker_args = []
    for action in actions:
        worker_args.append((asset_folder, assembly_dir, parts_fix, part_move, pose, save_sdf, optimize_path, min_sep, adaptive_sample, action, 0, False, force_mag))

    for (success, path, action) in parallel_execute(_check_assemblable_worker, worker_args, num_proc=num_proc, terminate_func=None, show_progress=False):
        if debug > 0:
            print(f'[check_assemblable] success: {success}, parts_fix: {parts_fix}, part_move: {part_move}, action: {action}, path_len: {len(path)}')
        if success and len(path) < best_path_len:
            best_path = path
            best_path_len = len(path)
            best_action = action

    if return_path:
        return best_action, best_path
    else:
        return best_action


def check_all_connection_assemblable(asset_folder, assembly_dir, parts=None, contact_eps=CONTACT_EPS, save_sdf=False, num_proc=1, debug=0, render=False):
    '''
    Check if all connected pairs of parts are disassemblable
    '''
    G = get_contact_graph(asset_folder, assembly_dir, parts, contact_eps=contact_eps, save_sdf=save_sdf)

    worker_args = []
    for pair in G.edges:
        part_a, part_b = pair
        worker_args.append([asset_folder, assembly_dir, [part_a], part_b, None, save_sdf, debug, render])

    failures = []
    for action, args in parallel_execute(check_assemblable, worker_args, num_proc=num_proc, show_progress=debug > 0, desc='check_all_connection_assemblable', return_args=True):
        success = action is not None
        part_fix, part_move = args[2][0], args[3]
        if debug > 0:
            print(f'[check_all_connection_assemblable] success: {success}, part_fix: {part_fix}, part_move: {part_move}, action: {action}')
        if not success:
            failures.append((part_fix, part_move))

    all_success = len(failures) == 0
    return all_success, failures


def check_given_connection_assemblable(asset_folder, assembly_dir, part_pairs, bidirection=False, save_sdf=False, num_proc=1, debug=0, render=False):
    '''
    Check if given connected pairs of parts are disassemblable
    '''
    worker_args = []
    for pair in part_pairs:
        part_a, part_b = pair
        worker_args.append([asset_folder, assembly_dir, [part_a], part_b, None, save_sdf, debug, render])
        if bidirection:
            worker_args.append([asset_folder, assembly_dir, [part_b], part_a, None, save_sdf, debug, render])

    failures = []
    for action, args in parallel_execute(check_assemblable, worker_args, num_proc=num_proc, show_progress=debug > 0, desc='check_given_connection_assemblable', return_args=True):
        success = action is not None
        part_fix, part_move = args[2][0], args[3]
        if debug > 0:
            print(f'[check_given_connection_assemblable] success: {success}, part_fix: {part_fix}, part_move: {part_move}, action: {action}')
        if not success:
            failures.append((part_fix, part_move))

    all_success = len(failures) == 0
    return all_success, failures


def check_path_collision(assembly_dir, part_move, parts_other, path, n_sample=None):
    '''
    Check if path of part_move collides with parts_other
    '''
    if len(parts_other) == 0: return []
    assembly = load_assembly_all_transformed(assembly_dir)
    col_manager_move = trimesh.collision.CollisionManager()
    col_manager_move.add_object(part_move, assembly[part_move]['mesh'])
    col_manager_other = trimesh.collision.CollisionManager()
    for part_id, part in assembly.items():
        if part_id in parts_other:
            col_manager_other.add_object(part_id, part['mesh_final'])
    parts_in_collision = []
    transforms = get_transform_from_path(path, n_sample=n_sample)
    for transform in transforms:
        col_manager_move.set_transform(part_move, transform)
        in_collision, col_pairs = col_manager_other.in_collision_other(col_manager_move, return_names=True)
        if in_collision:
            for col_pair in col_pairs:
                if col_pair[0] not in parts_in_collision:
                    parts_in_collision.append(col_pair[0])
    return parts_in_collision


def check_ground_collision(assembly_dir, parts):
    '''
    Check if parts collide with ground
    '''
    assembly = load_assembly_all_transformed(assembly_dir)
    col_manager = trimesh.collision.CollisionManager()
    for part_id in parts:
        col_manager.add_object(part_id, assembly[part_id]['mesh_final'])
    ground_mesh = trimesh.creation.box((1000, 1000, 0.2)) # NOTE: 0.1cm will be detected
    col_manager_ground = trimesh.collision.CollisionManager()
    col_manager_ground.add_object('ground', ground_mesh)
    in_collision, col_pairs = col_manager.in_collision_other(col_manager_ground, return_names=True)
    parts_in_collision = [col_pair[0] for col_pair in col_pairs]
    return parts_in_collision


def check_stable_noforce(asset_folder, assembly_dir, parts, save_sdf=False, timeout=None, allow_gap=False, debug=0, render=False):
    '''
    Check if stable without any external force
    '''
    planner = MultiPartNoForceStabilityPlanner(asset_folder, assembly_dir, parts, save_sdf=save_sdf, allow_gap=allow_gap)
    
    success, G = planner.check_success(timeout=timeout)
    if debug > 0:
        print(f'[check_stable_noforce] success: {success}')
        if render:
            SimRenderer().replay(planner.sim)

    return success, G


def check_stable(asset_folder, assembly_dir, parts_fix, parts_move, pose=None, save_sdf=False, timeout=None, allow_gap=False, debug=0, render=False):
    '''
    Check if gravitationally stable for a given fixed part
    '''
    planner = MultiPartStabilityPlanner(asset_folder, assembly_dir, parts_fix, parts_move, pose=pose, save_sdf=save_sdf, allow_gap=allow_gap)

    success, parts_fall = planner.check_success(timeout=timeout)
    if debug > 0:
        print(f'[check_stable] success: {success}, parts_fall: {parts_fall}, parts_fix: {parts_fix}, parts_move: {parts_move}')
        if render:
            SimRenderer().replay(planner.sim)

    return success, parts_fall


def get_stable_plan_1pose_serial(asset_folder, assembly_dir, parts, base_part, pose, max_fix=None, save_sdf=False, timeout=None, allow_gap=False, debug=0, render=False, return_count=False):
    '''
    Get all gravitationally stable plans given 1 pose through serial greedy search
    '''
    t_start = time()
    count = 0

    max_fix = len(parts) if max_fix is None else min(max_fix, len(parts))
    parts_fix = [] if base_part is None else [base_part]
    
    while True:

        parts_move = parts.copy()
        for part_fix in parts_fix:
            parts_move.remove(part_fix)

        if timeout is not None:
            timeout -= (time() - t_start)
            if timeout < 0:
                if return_count:
                    return None, count
                else:
                    return None
            t_start = time()

        success, parts_fall = check_stable(asset_folder, assembly_dir, parts_fix, parts_move, pose, save_sdf, timeout, allow_gap, debug, render)
        count += 1

        if debug > 0:
            print(f'[get_stable_plan_1pose_serial] success: {success}, n_fix: {len(parts_fix)}, parts_fall: {parts_fall}, parts_fix: {parts_fix}, parts_move: {parts_move}')

        if success:
            break
        else:
            if parts_fall is None:
                if return_count:
                    return None, count # timeout
                else:
                    return None
            parts_fix.extend(parts_fall)
        
        if len(parts_fix) > max_fix:
            if return_count:
                return None, count # failed
            else:
                return None

    if base_part is not None:
        parts_fix.remove(base_part)

    if return_count:
        return parts_fix, count
    else:
        return parts_fix


def get_stable_plan_1pose_parallel(asset_folder, assembly_dir, parts, base_part, pose=None, max_fix=None, save_sdf=False, timeout=None, allow_gap=False, num_proc=1, debug=0, render=False):
    '''
    Get all gravitationally stable plans given 1 pose through parallel greedy search
    '''
    t_start = time()

    max_fix = len(parts) if max_fix is None else min(max_fix, len(parts))

    if pose is not None:
        parts_fix = [] if base_part is None else [base_part]
        success, parts_fall = check_stable(asset_folder, assembly_dir, parts_fix, parts, pose, save_sdf, timeout, allow_gap, debug, render) # check if stable without any grippers
        if debug > 0:
            print(f'[get_stable_plan_1pose_parallel] success: {success}, n_fix: 0, parts_fall: {parts_fall}, parts_fix: {parts_fix}, parts_move: {parts}')
        if success:
            return []
        else:
            if parts_fall is None:
                return None # timeout

    if base_part is None:
        parts_fix_list = [[part_fix] for part_fix in parts]
    else:
        parts_fix_list = [[part_fix, base_part] for part_fix in parts if part_fix != base_part]
    
    while True:
        success_any = False

        if timeout is not None:
            timeout -= (time() - t_start)
            if timeout < 0:
                return None
            t_start = time()

        worker_args = []
        for parts_fix in parts_fix_list:
            if len(parts_fix) > max_fix: continue
            parts_move = parts.copy()
            for part_fix in parts_fix:
                parts_move.remove(part_fix)
            worker_args.append([asset_folder, assembly_dir, parts_fix, parts_move, pose, save_sdf, timeout, allow_gap, debug, render])

        if len(worker_args) == 0:
            return None # failed

        for (success, parts_fall), args in parallel_execute(check_stable, worker_args, num_proc=num_proc, show_progress=debug > 0, desc='get_stable_plan_1pose_parallel', return_args=True):
            parts_fix, parts_move = args[2], args[3]
            if debug > 0:
                print(f'[get_stable_plan_1pose_parallel] success: {success}, n_fix: {len(parts_fix)}, parts_fall: {parts_fall}, parts_fix: {parts_fix}, parts_move: {parts_move}')
            if success:
                success_any = True
            else:
                if parts_fall is None:
                    return None # timeout
                index = parts_fix_list.index(parts_fix)
                parts_fix_list[index].extend(parts_fall)
            if timeout is not None and time() - t_start > timeout:
                return None

        if success_any:
            break

    parts_fix_list = [parts_fix for parts_fix in parts_fix_list if len(parts_fix) <= max_fix]
    for parts_fix in parts_fix_list:
        if base_part is not None:
            parts_fix.remove(base_part)
    parts_fix_list = sorted(parts_fix_list, key=lambda x: len(x))
    return parts_fix_list
