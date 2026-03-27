import os
import sys

project_base_dir = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..'))
sys.path.append(project_base_dir)

import pickle
import numpy as np
import trimesh
from planning.robot.util_arm import get_arm_chain, get_gripper_pos_quat_from_arm_q
from planning.robot.geometry import load_part_meshes, load_arm_meshes, load_gripper_meshes, transform_gripper_meshes, transform_arm_meshes, get_buffered_gripper_meshes, get_gripper_meshes_transforms
from planning.robot.workcell import get_assembly_center


def render(arm_type, gripper_type, arm_meshes, gripper_meshes, object_meshes, grasps):
    render_meshes = [mesh for mesh in object_meshes]
    for grasp in grasps:
        gripper_meshes_i = transform_gripper_meshes(gripper_type, gripper_meshes, grasp.pos, grasp.quat, np.eye(4), grasp.open_ratio)
        if grasp.arm_pos is not None:
            arm_chain = get_arm_chain(arm_type, base_pos=grasp.arm_pos, base_euler=grasp.arm_euler)
            arm_meshes_i = transform_arm_meshes(arm_meshes, arm_chain, grasp.arm_q)
        else:
            arm_meshes_i = {}
        render_meshes += list(gripper_meshes_i.values()) + list(arm_meshes_i.values())
    trimesh.Scene(render_meshes).show()


def visualize_grasp_pair(assembly_dir, log_dir, part_a, part_b, grasp_a_id=None, grasp_b_id=None):
    part_col_manager = trimesh.collision.CollisionManager()
    gripper_a_col_manager = trimesh.collision.CollisionManager()
    gripper_b_col_manager = trimesh.collision.CollisionManager()

    asset_folder = os.path.join(project_base_dir, './assets')

    with open(os.path.join(log_dir, 'grasps.pkl'), 'rb') as fp:
        grasps_data = pickle.load(fp)
    gripper_type, arm_type = grasps_data['gripper'], grasps_data['arm']
    arm_meshes = load_arm_meshes(arm_type, asset_folder)
    has_ft_sensor_move = bool(grasps_data.get('ft_sensor', {}).get('move', False))
    gripper_meshes = load_gripper_meshes(gripper_type, asset_folder, has_ft_sensor=has_ft_sensor_move)
    gripper_meshes = get_buffered_gripper_meshes(gripper_type, gripper_meshes)
    
    part_meshes_final = load_part_meshes(assembly_dir, transform='final')
    for part_name, part_mesh in part_meshes_final.items():
        part_mesh.apply_translation(get_assembly_center(arm_type))
        part_col_manager.add_object(part_name, part_mesh)

    for gripper_name, gripper_mesh in gripper_meshes.items():
        gripper_a_col_manager.add_object(gripper_name + '_a', gripper_mesh)
        gripper_b_col_manager.add_object(gripper_name + '_b', gripper_mesh)

    grasps = grasps_data['grasps']
    grasps_a = {grasp[0].grasp_id: grasp for grasp in grasps[part_a]['move']}
    grasps_b = {grasp[0].grasp_id: grasp for grasp in grasps[part_b]['move']}

    while True:
        grasp_a_id_curr = np.random.choice(list(grasps_a.keys())) if grasp_a_id is None else grasp_a_id
        grasp_b_id_curr = np.random.choice(list(grasps_b.keys())) if grasp_b_id is None else grasp_b_id
        print('part A grasp:', grasp_a_id_curr, 'part B grasp:', grasp_b_id_curr)

        grasp_a_all, grasp_b_all = grasps_a[grasp_a_id_curr], grasps_b[grasp_b_id_curr]
        grasp_a = grasp_a_all[0]
        grasp_b = grasp_b_all[0]

        gripper_a_transforms = get_gripper_meshes_transforms(gripper_type, gripper_meshes, grasp_a.pos, grasp_a.quat, np.eye(4), grasp_a.open_ratio)
        gripper_b_transforms = get_gripper_meshes_transforms(gripper_type, gripper_meshes, grasp_b.pos, grasp_b.quat, np.eye(4), grasp_b.open_ratio)
        for gripper_name, _ in gripper_meshes.items():
            gripper_a_col_manager.set_transform(gripper_name + '_a', gripper_a_transforms[gripper_name])
            gripper_b_col_manager.set_transform(gripper_name + '_b', gripper_b_transforms[gripper_name])

        # Check gripper-part collisions
        for gripper_col_manager in [gripper_a_col_manager, gripper_b_col_manager]:
            in_collision, collision_data = part_col_manager.in_collision_other(gripper_col_manager, return_data=True)
            if in_collision:
                max_collision_data = {}
                for collision in collision_data:
                    collision_names = tuple(collision.names)
                    if collision_names not in max_collision_data:
                        max_collision_data[collision_names] = collision.depth
                    else:
                        max_collision_data[collision_names] = max(max_collision_data[collision_names], collision.depth)
                print('gripper-part collision:', max_collision_data)
            else:
                print('no gripper-part collision')

        # Check gripper-gripper collisions
        in_collision, collision_data = gripper_b_col_manager.in_collision_other(gripper_a_col_manager, return_data=True)
        if in_collision:
            max_collision_data = {}
            for collision in collision_data:
                collision_names = tuple(collision.names)
                if collision_names not in max_collision_data:
                    max_collision_data[collision_names] = collision.depth
                else:
                    max_collision_data[collision_names] = max(max_collision_data[collision_names], collision.depth)
            print('gripper-gripper collision:', max_collision_data)
        else:
            print('no gripper-gripper collision')

        render(arm_type, gripper_type, arm_meshes, gripper_meshes, part_meshes_final.values(), [grasp_a, grasp_b])

        if grasp_a_id is not None or grasp_b_id is not None or input('Continue? (y/n) ') == 'n':
            break


if __name__ == '__main__':
    from argparse import ArgumentParser

    parser = ArgumentParser()
    parser.add_argument('--assembly-dir', type=str, required=True, help='directory of assembly')
    parser.add_argument('--log-dir', type=str, required=True, help='directory to load precedence and save generated grasps')
    parser.add_argument('--part-a', type=str, required=True, help='first part id')
    parser.add_argument('--part-b', type=str, required=True, help='second part id')
    parser.add_argument('--grasp-a', type=int, default=None, help='grasp id for first part')
    parser.add_argument('--grasp-b', type=int, default=None, help='grasp id for second part')
    args = parser.parse_args()

    visualize_grasp_pair(args.assembly_dir, args.log_dir, args.part_a, args.part_b, args.grasp_a, args.grasp_b)
