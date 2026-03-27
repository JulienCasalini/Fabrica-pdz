import os
os.environ['OMP_NUM_THREADS'] = '1'
import sys

project_base_dir = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
sys.path.append(project_base_dir)

import numpy as np
import os
from argparse import ArgumentParser
from tqdm import tqdm
import trimesh
from time import time
from scipy.spatial.transform import Rotation as R
import pickle
import json

from assets.transform import get_transform_from_path
from planning.robot.util_grasp import compute_antipodal_pairs, generate_gripper_states, get_antipodal_aligned_grasp, sample_points_with_normal_alignment, get_grasp_info_from_gripper_state, get_reverse_grasp
from planning.robot.util_arm import get_arm_chain, get_ik_target_orientation, get_gripper_pos_quat_from_arm_q, get_ft_pos_from_gripper_pos_quat
from planning.robot.workcell import get_move_arm_box
from planning.robot.geometry import load_arm_meshes, transform_gripper_meshes, transform_arm_meshes, get_arm_meshes_transforms, get_gripper_meshes_transforms, get_buffered_arm_meshes, \
    get_gripper_base_name, get_gripper_open_ratio, get_gripper_finger_names, get_gripper_knuckle_names
from planning.config import RETRACT_OPEN_RATIO
from planning.run_grasp_gen import GraspGenerator, Grasp
from utils.parallel import parallel_execute


class GraspArmGenerator(GraspGenerator):

    def __init__(self, asset_folder, assembly_dir, preced_graph, gripper_type=None, arm_type=None, has_ft_sensor=None, seed=0, n_surface_pt=100, n_angle=10, antipodal_thres=0.95, ik_optimizer=None, ik_regularization=None, offset_delta=0.0, reduced_limit=0.0):
        GraspGenerator.__init__(self, asset_folder, assembly_dir, preced_graph, gripper_type=gripper_type, arm_type=arm_type, has_ft_sensor=has_ft_sensor['move'], seed=seed, n_surface_pt=n_surface_pt, n_angle=n_angle, antipodal_thres=antipodal_thres, offset_delta=offset_delta)

        # arm
        self.arm_type = arm_type
        self.arm_meshes = load_arm_meshes(arm_type, asset_folder)
        self.arm_meshes_buffered = get_buffered_arm_meshes(self.arm_meshes)
        self.arm_col_manager_buffered = trimesh.collision.CollisionManager()
        for name, mesh in self.arm_meshes_buffered.items():
            self.arm_col_manager_buffered.add_object(name, mesh)
        self.ik_optimizer = ik_optimizer
        self.ik_regularization = ik_regularization
        self.has_ft_sensor = has_ft_sensor

        self.arm_chains = {'move': get_arm_chain(arm_type, 'move', reduced_limit=reduced_limit)}

        # gripper knuckle
        self.gripper_knuckle_names = get_gripper_knuckle_names(self.gripper_type)
        self.gripper_knuckle_meshes = {name: self.gripper_meshes[name] for name in self.gripper_knuckle_names}

        # safety box
        self.box_col_manager = {}
        box_lower, box_upper = get_move_arm_box(arm_type)
        self.box_col_manager['move'] = trimesh.collision.CollisionManager()
        box_inner_mesh = trimesh.creation.box(bounds=np.vstack([box_lower - 0.1, box_upper]))
        box_outer_mesh = trimesh.creation.box(bounds=np.vstack([box_lower - 1.0, box_upper + 1.0]))
        box_mesh = box_outer_mesh.difference(box_inner_mesh)
        self.box_col_manager['move'].add_object('box', box_mesh)

    def visualize_col_managers(self, col_managers, other_meshes=[]):
        meshes = {}
        meshes.update(self.arm_meshes_buffered)
        meshes.update(self.gripper_meshes_buffered)
        meshes.update({name + '_open': mesh for name, mesh in self.gripper_meshes_buffered.items()})
        meshes.update(self.part_meshes)
        meshes_viz = []
        for col_manager in col_managers:
            transforms = {}
            for name in col_manager._objs:
                o = col_manager._objs[name]["obj"]
                transform_fcl = o.getTransform()
                transforms[name] = np.eye(4)
                transforms[name][:3, 3] = transform_fcl.getTranslation()
                transforms[name][:3, :3] = transform_fcl.getRotation()
            meshes_viz_i = {name: meshes[name].copy().apply_transform(transforms[name]) for name in transforms}
            meshes_viz.extend(list(meshes_viz_i.values()))
        trimesh.Scene(meshes_viz + list(other_meshes)).show()

    def check_grasp_feasible(self, grasp, part_id, verbose=False):
        n_timestep = 3
        parts_after = self.G_preced.nodes[part_id]['parts_after']

        path = self.G_preced.nodes[part_id]['path']
        if path is not None:
            part_transforms = get_transform_from_path(path, n_sample=n_timestep)
        else:
            part_transforms = [np.eye(4)]

        # grasp = get_antipodal_aligned_grasp(self.gripper_type, grasp) # NOTE: seems unstable for control
        grasps = {'move': [grasp.copy() for _ in range(len(part_transforms))]}

        parts_in_collision_move = set()

        '''
        Check move grasps against fixed-part collisions
        '''
        for timestep, part_transform in enumerate(part_transforms):
            part_rel_transform = part_transform @ np.linalg.inv(part_transforms[0])
            grasp_t = self.transform_grasp(grasp, part_rel_transform)
            if grasps['move'] is not None:
                grasps['move'][timestep] = grasp_t
            gripper_pos, gripper_quat, grasp_open_ratio = grasp_t.pos, grasp_t.quat, grasp_t.open_ratio
            ft_pos = get_ft_pos_from_gripper_pos_quat(self.gripper_type, gripper_pos, gripper_quat)

            if timestep == 0: # check collision for retract state
                retract_open_ratio = min(grasp_open_ratio + RETRACT_OPEN_RATIO, 1.0)
                open_ratios = [grasp_open_ratio, retract_open_ratio]
            else:
                open_ratios = [grasp_open_ratio]

            part_final_transforms = self.part_final_transforms.copy()
            part_final_transforms[part_id] = part_transform
            self.apply_transforms_to_col_manager(self.part_col_manager, part_final_transforms)

            for open_ratio in open_ratios:

                # gripper collision manager
                gripper_transforms = get_gripper_meshes_transforms(self.gripper_type, self.gripper_meshes, gripper_pos, gripper_quat, np.eye(4), min(open_ratio + 0.05, 1.0)) # NOTE: 0.05 for numerical stability in collision check
                self.apply_transforms_to_col_manager(self.gripper_col_manager, gripper_transforms)
                self.apply_transforms_to_col_manager(self.gripper_col_manager_buffered, gripper_transforms)

                # check gripper-ground collision
                if self.gripper_col_manager_buffered.in_collision_other(self.ground_col_manager):
                    if verbose: print('[check_grasp_feasible] gripper-ground collision')
                    if timestep == 0:
                        return None
                    else: # move grasp infeasible
                        grasps['move'] = None
                        break
                
                # check gripper-part collision
                _, contact_data = self.gripper_col_manager.in_collision_other(self.part_col_manager, return_data=True)
                for cdata in contact_data:
                    if part_id in cdata.names:
                        if timestep == 0:
                            return None
                        else: # move grasp infeasible
                            grasps['move'] = None
                            break
                if grasps['move'] is None: break
                _, contact_data = self.gripper_col_manager_buffered.in_collision_other(self.part_col_manager, return_data=True)
                for cdata in contact_data:
                    for part_id_i in self.part_ids:
                        if part_id_i == part_id: continue
                        if part_id_i in cdata.names:
                            if part_id_i in parts_after:
                                if verbose: print('[check_grasp_feasible] gripper-after parts collision')
                                if timestep == 0:
                                    return None
                                else:
                                    grasps['move'] = None
                                    break
                            parts_in_collision_move.add(part_id_i)
                    if grasps['move'] is None: break
                if grasps['move'] is None: break

                # check gripper knuckle-part collision (part can only be in between gripper fingers)
                if timestep == 0 and open_ratio == open_ratios[0] and len(self.gripper_knuckle_names) > 0:
                    gripper_knuckle_meshes = {name: mesh.copy().apply_transform(gripper_transforms[name]) for name, mesh in self.gripper_knuckle_meshes.items()}
                    knuckle_mesh = trimesh.util.concatenate(list(gripper_knuckle_meshes.values())).convex_hull
                    _, contact_data = self.part_col_manager.in_collision_single(knuckle_mesh, return_data=True)
                    for cdata in contact_data:
                        for part_id_i in self.part_ids:
                            if part_id_i == part_id: continue
                            if part_id_i in cdata.names:
                                if part_id_i in parts_after:
                                    if verbose: print('[check_grasp_feasible] gripper-knuckle-after parts collision')
                                    return None
                                parts_in_collision_move.add(part_id_i)

            for arm_type, arm_chain in self.arm_chains.items():
                if timestep > 0 and grasps['move'] is None: continue

                # check IK
                gripper_ori = get_ik_target_orientation(arm_chain, self.gripper_type, gripper_quat)
                if timestep == 0:
                    arm_q_default = arm_chain.active_to_full(arm_chain.rest_q)
                    optimizer = self.ik_optimizer
                    regularization_parameter = self.ik_regularization
                else:
                    arm_q_default = grasps['move'][timestep - 1].arm_q
                    optimizer = 'L-BFGS-B'
                    regularization_parameter = 0.0
                arm_q, ik_success = arm_chain.inverse_kinematics_above_ground(target_position=ft_pos if self.has_ft_sensor[arm_type] else gripper_pos, target_orientation=gripper_ori, orientation_mode='all', initial_position=arm_q_default, optimizer=optimizer, regularization_parameter=regularization_parameter)
                if not ik_success:
                    if verbose: print(f'[check_grasp_feasible] IK failed for {arm_type}')
                    grasps[arm_type] = None
                    continue
                debug_gripper_pos, debug_gripper_quat = get_gripper_pos_quat_from_arm_q(arm_chain, arm_q, self.gripper_type, has_ft_sensor=self.has_ft_sensor[arm_type])
                if not (np.allclose(gripper_pos, debug_gripper_pos, atol=1e-4) and np.allclose(gripper_quat, debug_gripper_quat, atol=1e-4)):
                    if verbose: print(f'[check_grasp_feasible] IK failed for {arm_type}')
                    grasps[arm_type] = None
                    continue
            
                # arm collision manager
                arm_transforms = get_arm_meshes_transforms(self.arm_meshes_buffered, arm_chain, arm_q)
                self.apply_transforms_to_col_manager(self.arm_col_manager_buffered, arm_transforms)

                # check arm-ground/box collision
                _, objs_in_collision_ground = self.arm_col_manager_buffered.in_collision_other(self.ground_col_manager, return_names=True)
                _, objs_in_collision_box = self.arm_col_manager_buffered.in_collision_other(self.box_col_manager[arm_type], return_names=True)
                objs_in_collision = list(objs_in_collision_ground) + list(objs_in_collision_box)
                for obj_pair in objs_in_collision:
                    if arm_chain.get_base_link_name() in obj_pair: continue
                    if verbose: print('[check_grasp_feasible] arm-ground collision')
                    grasps[arm_type] = None
                    break
                if grasps[arm_type] is None: continue

                # check arm-part collision
                _, objs_in_collision = self.arm_col_manager_buffered.in_collision_other(self.part_col_manager, return_names=True)
                for obj_pair in objs_in_collision:
                    if part_id in obj_pair:
                        if verbose: print('[check_grasp_feasible] arm-grasping part collision')
                        grasps[arm_type] = None
                        break
                    for part_id_i in self.part_ids:
                        if part_id_i in obj_pair:
                            if part_id_i in parts_after:
                                if verbose: print('[check_grasp_feasible] arm-after parts collision')
                                grasps[arm_type] = None
                                break
                            parts_in_collision_move.add(part_id_i)
                    if grasps[arm_type] is None: break
                if grasps[arm_type] is None: continue
            
                # check arm self-collision
                _, collision_names = self.arm_col_manager_buffered.in_collision_internal(return_names=True)
                for (col_arm_name1, col_arm_name2) in collision_names:
                    if arm_chain.check_colliding_links(col_arm_name1, col_arm_name2):
                        if verbose: print('[check_grasp_feasible] arm self-collision')
                        grasps[arm_type] = None
                        break
                if grasps[arm_type] is None: continue
            
                # check arm-gripper collision
                _, collision_names = self.gripper_col_manager.in_collision_other(self.arm_col_manager_buffered, return_names=True)
                for (col_gripper_name, col_arm_name) in collision_names:
                    if col_gripper_name != 'ft_sensor' and col_arm_name != arm_chain.get_eef_link_name():
                        if verbose: print('[check_grasp_feasible] arm-gripper collision')
                        grasps[arm_type] = None
                        break
                if grasps[arm_type] is None: continue

                grasps[arm_type][timestep].arm_pos = arm_chain.base_pos
                grasps[arm_type][timestep].arm_euler = arm_chain.base_euler
                grasps[arm_type][timestep].arm_q = arm_q

            if grasps['move'] is None:
                return None
            
        '''
        Check retract grasp reachability
        '''
        if grasps['move'] is not None:
            grasps['move'][0] = self.compute_retract_grasp(grasps['move'][0], 'move')
            if grasps['move'][0].arm_q_retract is None:
                grasps['move'] = None
            else:
                for i in range(1, len(grasps['move'])):
                    grasps['move'][i].pos_retract = grasps['move'][0].pos_retract
                    grasps['move'][i].arm_q_retract = grasps['move'][0].arm_q_retract
        if grasps['move'] is None:
            return None
        
        '''
        Assign results
        '''
        if grasps['move'] is not None:
            for grasp in grasps['move']:
                grasp.parts_in_collision_move = list(parts_in_collision_move)
            
        return grasps
    
    def compute_contact_points(self, grasp, part_id, n_sample=1000):
        part_mesh = self.part_meshes[part_id].copy()
        part_mesh.apply_transform(self.part_final_transforms[part_id])

        gripper_pos, gripper_quat, open_ratio = grasp.pos, grasp.quat, grasp.open_ratio
        gripper_finger_meshes = {name: mesh.copy() for name, mesh in self.gripper_meshes_visual.items() if name in get_gripper_finger_names(self.gripper_type)}
        gripper_finger_meshes = transform_gripper_meshes(self.gripper_type, gripper_finger_meshes, gripper_pos, gripper_quat, np.eye(4), open_ratio - 0.01) # NOTE: 0.01 for slight penetration

        grasp_info = get_grasp_info_from_gripper_state(self.gripper_type, grasp.pos, grasp.quat, grasp.open_ratio)

        contact_points = []
        for name, mesh in gripper_finger_meshes.items():
            assert 'left' in name or 'right' in name
            l2r_direction = grasp_info['l2r_direction'] if 'left' in name else -grasp_info['l2r_direction']
            if self.arm_type == 'panda': l2r_direction = -l2r_direction # TODO: fix bug for panda!
            gripper_surface_points, _ = sample_points_with_normal_alignment(mesh, l2r_direction, n_sample)
            # trimesh.Scene([mesh, trimesh.PointCloud(gripper_surface_points, color=[255,0,0])]).show()
            # gripper_surface_points = mesh.sample(n_sample)
            contact_points.extend(gripper_surface_points[part_mesh.contains(gripper_surface_points)])

        grasp.contact_points = contact_points
        return grasp

    def compute_retract_grasp(self, grasp, arm_type):
        grasp = super().compute_retract_grasp(grasp)
        gripper_pos_retract, gripper_ori_retract = grasp.pos_retract, get_ik_target_orientation(self.arm_chains[arm_type], self.gripper_type, grasp.quat)
        grasp.arm_q_retract, ik_success = self.arm_chains[arm_type].inverse_kinematics(target_position=gripper_pos_retract, target_orientation=gripper_ori_retract, orientation_mode='all', initial_position=grasp.arm_q, optimizer=self.ik_optimizer, regularization_parameter=self.ik_regularization)
        if not ik_success: grasp.arm_q_retract = None
        return grasp
    
    def generate_grasps(self, part_id, max_n_grasp=None, n_proc=1, verbose=False):
        grasps_cand = []
        grasp_id = 0

        part_mesh = self.part_meshes[part_id].copy()
        part_mesh.apply_transform(self.part_final_transforms[part_id])

        collision_meshes = []
        # for part_after in self.G_preced.nodes[part_id]['parts_after']: # NOTE: disabled due to slowing down
        #     collision_meshes.append(self.part_meshes[part_after].copy().apply_transform(self.part_final_transforms[part_after]))

        # compute antipodal points
        antipodal_pairs = compute_antipodal_pairs(part_mesh, sample_budget=self.n_surface_pt, antipodal_thres=self.antipodal_thres, collision_meshes=collision_meshes)
        for antipodal_points in antipodal_pairs:
            open_ratio = get_gripper_open_ratio(self.gripper_type, antipodal_points)
            if open_ratio is None or open_ratio > 0.95: continue

            # compute grasps
            for antipodal_points_i in [antipodal_points]:
            # for antipodal_points_i in [antipodal_points, antipodal_points[::-1]]: # NOTE: more grasps but slower
                gripper_pos_list, gripper_quat_list = generate_gripper_states(self.gripper_type, antipodal_points_i, open_ratio, self.n_angle, offset_delta=self.offset_delta)
                for gripper_pos, gripper_quat in zip(gripper_pos_list, gripper_quat_list):
                    grasp = Grasp(part_id, grasp_id, gripper_pos, gripper_quat, open_ratio)
                    grasp_id += 1
                    grasps_cand.append(grasp)

        # calculate gripper-part contact area
        grasps_cand_new = []
        args = [(grasp, part_id, self.n_surface_pt) for grasp in grasps_cand]
        for grasp in parallel_execute(self.compute_contact_points, args, num_proc=n_proc, show_progress=verbose, desc='contact area computation'):
            if len(grasp.contact_points) == 0:
                continue
            grasps_cand_new.append(grasp)
        grasps_cand = grasps_cand_new

        # check grasp feasibility
        grasps = []
        args = [(grasp, part_id, False if n_proc > 1 else verbose) for grasp in grasps_cand]
        for grasp in parallel_execute(self.check_grasp_feasible, args, num_proc=n_proc, show_progress=verbose, desc='grasp generation'):
            if grasp is not None:
                grasps.append(grasp)

        # transform from [{'move': grasp_move}, ...] to {'move': [grasp_move, ...]}
        grasps_new = {'move': []}
        for grasp in grasps:
            if grasp['move'] is not None:
                grasps_new['move'].append(grasp['move'])
        grasps = grasps_new

        # limit number of grasps
        if max_n_grasp is not None:
            random_move_indices = np.random.choice(len(grasps['move']), min(max_n_grasp, len(grasps['move'])), replace=False)
            grasps['move'] = [grasps['move'][i] for i in random_move_indices]

        if verbose:
            print(f'[generate_grasps] {len(grasps["move"])} move grasps generated for part {part_id}')
        
        return grasps
    
    def generate_grasps_all(self, max_n_grasp=None, n_proc=1, verbose=False):
        grasps = {part_id: [] for part_id in self.part_ids}
        args = [(part_id, max_n_grasp, max(n_proc // len(self.part_ids), 1), False) for part_id in self.part_ids]
        for grasps_i, ret_arg in parallel_execute(self.generate_grasps, args, num_proc=min(n_proc, len(self.part_ids)), return_args=True, show_progress=verbose, desc='grasp generation'):
            part_id = ret_arg[0]
            grasps[part_id] = grasps_i
            # self.visualize_grasps([g[0] for g in grasps_i['move']])
        
        if verbose:
            for part_id, grasps_i in grasps.items():
                print(f'[generate_grasps_all] {len(grasps_i["move"])} move grasps generated for part {part_id}')

        return grasps
    

def run_grasp_arm_gen(assembly_dir, log_dir, gripper, arm, ft_sensor, seed, n_surface_pt, n_angle, antipodal_thres, ik_optimizer, ik_regularization, offset_delta, reduced_limit, max_n_grasp, num_proc, verbose):
    asset_folder = os.path.join(project_base_dir, './assets')

    precedence_path = os.path.join(log_dir, 'precedence.pkl')
    if not os.path.exists(precedence_path):
        print(f'[run_grasp_arm_gen] {precedence_path} not found')
        return
    
    with open(precedence_path, 'rb') as fp:
        G_preced = pickle.load(fp)

    has_ft_sensor = {'move': ft_sensor == 'move'}

    t_start = time()
    grasp_generator = GraspArmGenerator(asset_folder, assembly_dir, G_preced, gripper, arm, has_ft_sensor,
        seed, n_surface_pt, n_angle, antipodal_thres, ik_optimizer, ik_regularization, offset_delta, reduced_limit)

    grasps_all = grasp_generator.generate_grasps_all(max_n_grasp=max_n_grasp, n_proc=num_proc, verbose=verbose)

    if log_dir is not None:
        os.makedirs(log_dir, exist_ok=True)
        with open(os.path.join(log_dir, 'grasps.pkl'), 'wb') as fp:
            pickle.dump(
                {
                    'gripper': gripper,
                    'arm': arm,
                    'ft_sensor': has_ft_sensor,
                    'grasps': grasps_all, 
                    'grasp_id_pairs': {},
                    'settings': {
                        'n_surface_pt': n_surface_pt,
                        'n_angle': n_angle,
                        'antipodal_thres': antipodal_thres,
                        'optimizer': ik_optimizer,
                        'offset_delta': offset_delta,
                        'max_n_grasp': max_n_grasp
                    }
                }, fp
            )

        success = True
        with open(os.path.join(log_dir, 'grasp_stats.txt'), 'w') as fp:
            fp.write('--- grasp stats ---\n')
            for part_id, grasps in grasps_all.items():
                fp.write(f'part {part_id}: {len(grasps["move"])} move\n')
                if len(grasps["move"]) == 0:
                    success = False
        
        stats_path = os.path.join(log_dir, 'stats.json')
        with open(stats_path, 'r') as fp:
            stats = json.load(fp)
        stats['grasp_gen'] = {'success': success, 'time': round(time() - t_start, 2)}  
        with open(stats_path, 'w') as fp:
            json.dump(stats, fp)


if __name__ == '__main__':
    parser = ArgumentParser()
    parser.add_argument('--assembly-dir', type=str, required=True, help='directory of assembly')
    parser.add_argument('--log-dir', type=str, required=True, help='directory to load precedence and save generated grasps')
    parser.add_argument('--gripper', type=str, default='panda', choices=['panda', 'robotiq-85', 'robotiq-140'], help='gripper type')
    parser.add_argument('--arm', type=str, default='panda')
    parser.add_argument('--ft-sensor', type=str, default='none', choices=['none', 'move'], help='force torque sensor installed')
    parser.add_argument('--max-n-grasp', type=int, default=None, help='maximum number of grasps per part')
    parser.add_argument('--n-surface-pt', type=int, default=200, help='number of surface point samples for generating antipodal pairs')
    parser.add_argument('--n-angle', type=int, default=10, help='number of grasp angle samples')
    parser.add_argument('--antipodal-thres', type=float, default=0.95)
    parser.add_argument('--ik-optimizer', type=str, default='least_squares', help='IK optimizer')
    parser.add_argument('--ik-regularization', type=float, default=1.0, help='IK regularization')
    parser.add_argument('--offset-delta', type=float, default=0.0)
    parser.add_argument('--reduced-limit', type=float, default=0.1, help='reduced joint limit in percentage')
    parser.add_argument('--num-proc', type=int, default=1, help='number of processes')
    parser.add_argument('--seed', type=int, default=0, help='random seed')
    parser.add_argument('--verbose', action='store_true', default=False, help='verbose')
    args = parser.parse_args()

    run_grasp_arm_gen(args.assembly_dir, args.log_dir, args.gripper, args.arm, args.ft_sensor, args.seed, args.n_surface_pt, args.n_angle, args.antipodal_thres, args.ik_optimizer, args.ik_regularization, args.offset_delta, args.reduced_limit, args.max_n_grasp, args.num_proc, args.verbose)
