import os
import sys

project_base_dir = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..'))
sys.path.append(project_base_dir)

import numpy as np
import trimesh
import os
from scipy.spatial.transform import Rotation as R, Slerp

from assets.transform import get_transform_matrix_quat
from planning.path.rrt_connect import rrt_connect
from planning.path.rrt_star import rrt_star
from planning.path.meta import direct_path
from planning.path.smoothing import smooth_path
from planning.robot.util_arm import get_gripper_pos_quat_from_arm_q, get_ik_target_orientation, get_gripper_basis_directions
from planning.robot.geometry import load_arm_meshes, load_gripper_meshes, transform_arm_meshes, transform_gripper_meshes, get_arm_meshes_transforms, get_gripper_meshes_transforms, get_buffered_arm_meshes, get_buffered_gripper_meshes, get_buffered_meshes, get_gripper_grasp_base_offset
from utils.common import TimeStamp


DUAL_ARM_COL_CHECK = True
SELF_ARM_INTERSECT_CHECK = True
MAX_LIN_SPEED = 5 # cm/s
MAX_ANG_SPEED = 1 # rad/s
N_IK_RESTART = 20 # chain's default is 3


def interpolate_angles(start_angle, end_angle, num_steps, bidirectional):
    if bidirectional: # if joint angle can take [-2pi, 2pi]
        angular_distance = (end_angle - start_angle) % (2 * np.pi)
        if angular_distance > np.pi:
            angular_distance -= 2 * np.pi
        step_size = angular_distance / num_steps
        interpolated_angles = []
        current_angle = start_angle
        for _ in range(num_steps + 1):  # including the start and end angles
            interpolated_angles.append(current_angle)
            current_angle = (current_angle + step_size) % (2 * np.pi)
    else:
        interpolated_angles = np.linspace(start_angle, end_angle, num_steps + 1)
    return np.array(interpolated_angles)


def interpolate_qs(arm_type, start_q, end_q, num_steps):
    interpolated_qs = np.zeros((num_steps + 1, len(start_q)))
    for i in range(len(start_q)):
        if arm_type == 'xarm7':
            bidirectional = i in [0, 2, 4, 6]
        elif arm_type == 'panda':
            bidirectional = False
        elif arm_type == 'ur5e':
            bidirectional = i in [0, 1, 3, 4, 5]
        elif arm_type == 'kuka':
            bidirectional = False # no kuka joint has a full [-2pi, 2pi] range (A1/A3/A5 +-170deg, A7 +-175deg)
        else:
            raise NotImplementedError
        interpolated_qs[:, i] = interpolate_angles(start_q[i], end_q[i], num_steps, bidirectional)
    return np.array(interpolated_qs)


def interpolate_arm_path(arm_type, original_path, distance_fn, max_lin_speed=MAX_LIN_SPEED, max_ang_speed=MAX_ANG_SPEED):
    fps = 30
    segment_lin_dist = max_lin_speed / fps
    segment_ang_dist = max_ang_speed / fps
    interpolated_path = np.array([original_path[0]])

    for i in range(1, len(original_path)):
        lin_dist_i = distance_fn(original_path[i - 1], original_path[i])
        lin_interp_steps = int(lin_dist_i // segment_lin_dist)
        ang_diff_i = np.abs(original_path[i] - original_path[i - 1])
        ang_diff_i = np.minimum(ang_diff_i, 2 * np.pi - ang_diff_i)
        ang_dist_i = np.max(ang_diff_i)
        ang_interp_steps = int(ang_dist_i // segment_ang_dist)
        interp_steps = max(lin_interp_steps, ang_interp_steps)
        if interp_steps > 1:
            interp_qs = interpolate_qs(arm_type, original_path[i - 1], original_path[i], interp_steps)[1:] # ignore start
            interpolated_path = np.vstack([interpolated_path, interp_qs])
        else:
            interpolated_path = np.vstack([interpolated_path, original_path[i]])
    return interpolated_path


def interpolate_transformations(T1, T2, num_steps):
    # Extract rotation and translation components
    R1, t1 = T1[:3, :3], T1[:3, 3]
    R2, t2 = T2[:3, :3], T2[:3, 3]
    
    # Convert rotation matrices to quaternions
    rot1 = R.from_matrix(R1)
    rot2 = R.from_matrix(R2)
    
    # Define the SLERP object
    slerp = Slerp([0, 1], R.from_quat([rot1.as_quat(), rot2.as_quat()]))
    
    # Generate interpolation points
    t_vals = np.linspace(0, 1, num_steps + 1)  # N+1 points including start and end
    interpolated_rots = slerp(t_vals)  # SLERP interpolation
    
    # Interpolate translation vectors linearly
    interpolated_translations = [(1 - alpha) * t1 + alpha * t2 for alpha in t_vals]
    
    # Combine into transformation matrices
    interpolated_transformations = []
    for R_i, t_i in zip(interpolated_rots.as_matrix(), interpolated_translations):
        T_i = np.eye(4)
        T_i[:3, :3] = R_i
        T_i[:3, 3] = t_i
        interpolated_transformations.append(T_i)
    
    return interpolated_transformations


class ArmMotionPlanner: # NOTE: all input/output q is full unless specified active

    def __init__(self, arm_chain, gripper_type, has_ft_sensor=False, arm_box=None, optimizer=None, stamp=None):
        self.arm_chain = arm_chain
        self.arm_type = arm_chain.arm_type
        self.arm_rest_q_active = arm_chain.rest_q
        # self.step_size = 5
        self.step_size = 0.5 # TODO: check
        self.min_num_steps = 10
        asset_folder = os.path.join(project_base_dir, 'assets')
        self.arm_meshes = load_arm_meshes(self.arm_type, asset_folder, visual=False, convex=True)
        self.arm_meshes_buffered = get_buffered_arm_meshes(self.arm_meshes)
        self.gripper_type = gripper_type
        self.has_ft_sensor = has_ft_sensor
        self.gripper_meshes = load_gripper_meshes(gripper_type, asset_folder, has_ft_sensor=has_ft_sensor, visual=False) # NOTE: has_ft_sensor may have issue if other arm is different
        self.gripper_meshes_buffered = get_buffered_gripper_meshes(self.gripper_type, self.gripper_meshes)
        self.arm_box = arm_box
        self.optimizer = optimizer
        if stamp is None:
            self.stamp = TimeStamp()
        else:
            self.stamp = stamp

        self.gripper_col_manager = trimesh.collision.CollisionManager()
        for name, mesh in self.gripper_meshes.items():
            self.gripper_col_manager.add_object(name, mesh)

        self.arm_col_manager = trimesh.collision.CollisionManager()
        self.arm_col_manager_buffered = trimesh.collision.CollisionManager()
        self.gripper_col_manager_buffered = trimesh.collision.CollisionManager()
        self.other_col_manager = trimesh.collision.CollisionManager()
        self.other_col_manager_buffered = trimesh.collision.CollisionManager()
        for name, mesh in self.arm_meshes.items():
            self.arm_col_manager.add_object(name, mesh)
            self.other_col_manager.add_object(name, mesh)
        for name, mesh in self.arm_meshes_buffered.items():
            self.arm_col_manager_buffered.add_object(name, mesh)
            self.other_col_manager_buffered.add_object(name, mesh)
        for name, mesh in self.gripper_meshes.items():
            self.other_col_manager.add_object(name, mesh)
        for name, mesh in self.gripper_meshes_buffered.items():
            self.gripper_col_manager_buffered.add_object(name, mesh)
            self.other_col_manager_buffered.add_object(name, mesh)
        
        self.ground_col_manager = trimesh.collision.CollisionManager()
        self.ground_col_manager_buffered = trimesh.collision.CollisionManager()
        self.ground_mesh = trimesh.creation.box((100, 100, 0.4)) # NOTE: 0.2cm safety
        self.ground_mesh_buffered = get_buffered_meshes(self.ground_mesh, buffer=1.0)
        self.ground_col_manager.add_object('ground', self.ground_mesh)
        self.ground_col_manager_buffered.add_object('ground', self.ground_mesh_buffered)
        # static workcell obstacles (e.g. the arm mounting blocks in the real kuka cell)
        from planning.robot.workcell import get_workcell_obstacle_boxes
        for idx, (lower, upper) in enumerate(get_workcell_obstacle_boxes(self.arm_type)):
            obstacle_mesh = trimesh.creation.box(bounds=np.vstack([lower, upper]))
            self.ground_col_manager.add_object(f'obstacle_{idx}', obstacle_mesh)
            self.ground_col_manager_buffered.add_object(f'obstacle_{idx}', obstacle_mesh)
        self.box_mesh = None
        if self.arm_box is not None:
            box_lower, box_upper = self.arm_box
            box_inner_mesh = trimesh.creation.box(bounds=np.vstack([box_lower - 0.1, box_upper]))
            box_outer_mesh = trimesh.creation.box(bounds=np.vstack([box_lower - 1.0, box_upper + 1.0]))
            self.box_mesh = box_outer_mesh.difference(box_inner_mesh)
            self.ground_col_manager.add_object('box', self.box_mesh)
            self.ground_col_manager_buffered.add_object('box', self.box_mesh)

            # arm_meshes = transform_arm_meshes(self.arm_meshes, self.arm_chain, self.arm_chain.active_to_full(self.arm_chain.rest_q))
            # trimesh.Scene([self.box_mesh, *arm_meshes.values()]).show()

    def transform_meshes(self, q, open_ratio, move_pickup_mesh=None, gripper_pickup_transform=None, arm_chain=None, has_ft_sensor=None, buffered=False):
        if arm_chain is None: arm_chain = self.arm_chain
        if has_ft_sensor is None: has_ft_sensor = self.has_ft_sensor

        # calculate arm transform
        arm_meshes_i = transform_arm_meshes(self.arm_meshes if not buffered else self.arm_meshes_buffered, arm_chain, q)

        # calculate gripper transform
        gripper_pos, gripper_quat = get_gripper_pos_quat_from_arm_q(arm_chain, q, self.gripper_type, has_ft_sensor=has_ft_sensor)
        gripper_meshes_i = transform_gripper_meshes(self.gripper_type, self.gripper_meshes if not buffered else self.gripper_meshes_buffered, gripper_pos, gripper_quat, np.eye(4), open_ratio)

        # calculate move part transform
        if move_pickup_mesh is None:
            move_mesh_i = None
        else:
            gripper_transform = get_transform_matrix_quat(gripper_pos, gripper_quat)
            move_transform = gripper_transform @ np.linalg.inv(gripper_pickup_transform)
            move_mesh_i = move_pickup_mesh.copy()
            move_mesh_i.apply_transform(move_transform)

        return arm_meshes_i, gripper_meshes_i, move_mesh_i

    def get_meshes_transforms(self, q, open_ratio, move_pickup_mesh, gripper_pickup_transform):
        arm_meshes_transforms = get_arm_meshes_transforms(self.arm_meshes, self.arm_chain, q)
        gripper_pos, gripper_quat = get_gripper_pos_quat_from_arm_q(self.arm_chain, q, self.gripper_type, has_ft_sensor=self.has_ft_sensor)
        gripper_meshes_transforms = get_gripper_meshes_transforms(self.gripper_type, self.gripper_meshes, gripper_pos, gripper_quat, np.eye(4), open_ratio)
        if move_pickup_mesh is None:
            move_transform_global = None
        else:
            gripper_transform = get_transform_matrix_quat(gripper_pos, gripper_quat)
            move_transform_global = gripper_transform @ np.linalg.inv(gripper_pickup_transform)
        return arm_meshes_transforms, gripper_meshes_transforms, move_transform_global

    def get_meshes_transforms_active(self, q, open_ratio, move_pickup_mesh, gripper_pickup_transform):
        return self.get_meshes_transforms(self.arm_chain.active_to_full(q), open_ratio, move_pickup_mesh, gripper_pickup_transform)

    def get_meshes_transforms_other(self, arm_chain_other, q_other, open_ratio_other, has_ft_sensor_other):
        arm_meshes_transforms = get_arm_meshes_transforms(self.arm_meshes, arm_chain_other, q_other)
        gripper_pos, gripper_quat = get_gripper_pos_quat_from_arm_q(arm_chain_other, q_other, self.gripper_type, has_ft_sensor=has_ft_sensor_other)
        gripper_meshes_transforms = get_gripper_meshes_transforms(self.gripper_type, self.gripper_meshes, gripper_pos, gripper_quat, np.eye(4), open_ratio_other)
        return arm_meshes_transforms, gripper_meshes_transforms

    def apply_transforms_to_col_manager(self, col_manager, transforms):
        for name, mesh in transforms.items():
            col_manager.set_transform(name, mesh)

    def visualize_col_managers(self, col_managers, other_meshes=[]):
        meshes = {}
        meshes.update(self.arm_meshes_buffered)
        meshes.update(self.gripper_meshes_buffered)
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

    def visualize_meshes(self, q, open_ratio, move_pickup_mesh=None, gripper_pickup_transform=None, still_meshes=None, other_arm_chain=None, other_q=None, other_open_ratio=None, other_has_ft_sensor=None, buffered=False):
        arm_meshes_i, gripper_meshes_i, move_mesh_i = self.transform_meshes(q, open_ratio, move_pickup_mesh, gripper_pickup_transform, has_ft_sensor=self.has_ft_sensor, buffered=buffered)
        all_meshes = [*arm_meshes_i.values(), *gripper_meshes_i.values()]
        if move_mesh_i is not None:
            all_meshes.append(move_mesh_i)
        if still_meshes is not None:
            all_meshes.extend(still_meshes)
        if other_arm_chain is not None:
            arm_meshes_other_i, gripper_meshes_other_i, _ = self.transform_meshes(other_q, other_open_ratio, arm_chain=other_arm_chain, has_ft_sensor=other_has_ft_sensor, buffered=buffered)
            all_meshes.extend([*arm_meshes_other_i.values(), *gripper_meshes_other_i.values()])
        # if self.box_mesh is not None:
        #     all_meshes.append(self.box_mesh)
        trimesh.Scene(all_meshes).show()

    def visualize_meshes_active(self, q, *args, **kwargs):
        return self.visualize_meshes(self.arm_chain.active_to_full(q), *args, **kwargs)

    def get_fns(self, move_pickup_mesh, gripper_pickup_transform, still_meshes, open_ratio, arm_chain_other=None, arm_q_other=None, open_ratio_other=None, has_ft_sensor_other=False, buffered=True, verbose=False, support_mesh_indices=None, gripper_target_mesh_indices=None):

        # move part collision manager
        if move_pickup_mesh is not None:
            move_col_manager = trimesh.collision.CollisionManager()
            move_col_manager.add_object('move', move_pickup_mesh)
        else:
            move_col_manager = None

        # still part collision manager
        still_meshes_buffered = get_buffered_meshes(still_meshes, buffer=0.5)
        part_col_manager = trimesh.collision.CollisionManager()
        for idx, mesh in enumerate(still_meshes):
            part_col_manager.add_object(f'part_still_{idx}', mesh)
        part_col_manager_buffered = trimesh.collision.CollisionManager()
        for idx, mesh in enumerate(still_meshes_buffered):
            part_col_manager_buffered.add_object(f'part_still_{idx}', mesh)
        support_mesh_names = {
            f'part_still_{idx}' for idx in (support_mesh_indices or [])
        }
        gripper_target_mesh_names = {
            f'part_still_{idx}' for idx in (gripper_target_mesh_indices or [])
        }

        # other arm collision manager
        if arm_chain_other is not None and DUAL_ARM_COL_CHECK:
            assert arm_q_other is not None and open_ratio_other is not None
            arm_transforms_other, gripper_transforms_other = self.get_meshes_transforms_other(arm_chain_other, arm_q_other, open_ratio_other, has_ft_sensor_other)
            self.apply_transforms_to_col_manager(self.other_col_manager_buffered, arm_transforms_other)
            self.apply_transforms_to_col_manager(self.other_col_manager_buffered, gripper_transforms_other)
            self.apply_transforms_to_col_manager(self.other_col_manager, arm_transforms_other)
            self.apply_transforms_to_col_manager(self.other_col_manager, gripper_transforms_other)
            other_col_manager_buffered = self.other_col_manager_buffered
            other_col_manager = self.other_col_manager
        else:
            other_col_manager_buffered = None
            other_col_manager = None

        # consider gripper base offset in distance function
        tcp_offset = get_gripper_grasp_base_offset(self.gripper_type, open_ratio)

        def distance_fn(q1, q2, use_all_joints=True, average=True): # NOTE: use all joints or only the endeffector joint
            fk1 = self.arm_chain.forward_kinematics_active(q1, full_kinematics=True)
            fk2 = self.arm_chain.forward_kinematics_active(q2, full_kinematics=True)
            if self.arm_type == 'ur5e':
                tcp1 = fk1[-1][:3, 3] + fk1[-1][:3, 0] * tcp_offset
                tcp2 = fk2[-1][:3, 3] + fk2[-1][:3, 0] * tcp_offset
            else:
                tcp1 = fk1[-1][:3, 3] + fk1[-1][:3, 2] * tcp_offset
                tcp2 = fk2[-1][:3, 3] + fk2[-1][:3, 2] * tcp_offset
            dist = np.linalg.norm(tcp1 - tcp2)
            if use_all_joints:
                for i in range(len(fk1)):
                    dist += np.linalg.norm(fk1[i][:3, 3] - fk2[i][:3, 3])
                if average:
                    dist /= len(fk1) + 1
            return dist

        def collision_fn(q, buffered=buffered, move_ground_buffer=True, allow_move_support_contact=False, allow_gripper_target_contact=False):

            # transform arm and gripper meshes
            arm_transforms_i, gripper_transforms_i, move_transform_global = self.get_meshes_transforms_active(q, open_ratio, move_pickup_mesh, gripper_pickup_transform)
            self.apply_transforms_to_col_manager(self.arm_col_manager_buffered, arm_transforms_i)
            if not buffered:
                self.apply_transforms_to_col_manager(self.arm_col_manager, arm_transforms_i)
            self.apply_transforms_to_col_manager(self.gripper_col_manager_buffered, gripper_transforms_i)
            self.apply_transforms_to_col_manager(self.gripper_col_manager, gripper_transforms_i)
            if move_transform_global is not None:
                self.apply_transforms_to_col_manager(move_col_manager, {'move': move_transform_global})

            # check collision between arm and ground/box (honor the buffered flag so the
            # unbuffered fallback does not reject configs that merely graze the workspace
            # box within the buffer)
            arm_col_manager_ground = self.arm_col_manager_buffered if buffered else self.arm_col_manager
            _, objs_in_collision = arm_col_manager_ground.in_collision_other(self.ground_col_manager, return_names=True)
            for obj_pair in objs_in_collision:
                if self.arm_chain.get_base_link_name() in obj_pair: continue
                if verbose:
                    print(f'collision detected: arm and ground {tuple(obj_pair)}')
                return True

            # check collision between gripper and ground
            gripper_col_manager = self.gripper_col_manager_buffered if buffered else self.gripper_col_manager
            if gripper_col_manager.in_collision_other(self.ground_col_manager):
                if verbose:
                    print('collision detected: gripper and ground')
                return True

            # check collision between move part and ground
            if move_col_manager is not None and move_col_manager.in_collision_other(self.ground_col_manager_buffered if move_ground_buffer else self.ground_col_manager) and not allow_move_support_contact:
                if verbose:
                    print('collision detected: move part and ground')
                return True

            # check collision between arm and grippers
            _, objs_in_collision = self.arm_col_manager_buffered.in_collision_other(self.gripper_col_manager_buffered, return_names=True)
            for obj_pair in objs_in_collision:
                if 'ft_sensor' in obj_pair or self.arm_chain.get_eef_link_name() in obj_pair: continue
                if verbose:
                    print('collision detected: arm and gripper')
                return True

            # check collision between arm and parts
            part_col_manager_i = part_col_manager_buffered if buffered else part_col_manager
            if self.arm_col_manager_buffered.in_collision_other(part_col_manager_i):
                if verbose:
                    print('collision detected: arm and part')
                return True
            
            # check collision between arm and move part
            if move_col_manager is not None and self.arm_col_manager_buffered.in_collision_other(move_col_manager):
                if verbose:
                    print('collision detected: arm and move part')
                return True
            
            # check collision between gripper and parts (NOTE: unbuffered gripper)
            if verbose or allow_gripper_target_contact:
                gripper_part_collision, gripper_part_collision_names = self.gripper_col_manager.in_collision_other(part_col_manager_i, return_names=True)
            else:
                gripper_part_collision = self.gripper_col_manager.in_collision_other(part_col_manager_i)
                gripper_part_collision_names = set()
            if gripper_part_collision:
                disallowed_contacts = {
                    pair for pair in gripper_part_collision_names
                    if not any(name in gripper_target_mesh_names for name in pair)
                }
                if not allow_gripper_target_contact or disallowed_contacts:
                    if verbose:
                        names = disallowed_contacts if allow_gripper_target_contact else gripper_part_collision_names
                        print('collision detected: gripper and part', sorted(names))
                    return True

            # check collision between move part and parts
            move_part_collision = False
            move_part_collision_names = set()
            if move_col_manager is not None:
                if verbose or allow_move_support_contact:
                    move_part_collision, move_part_collision_names = part_col_manager_i.in_collision_other(move_col_manager, return_names=True)
                else:
                    move_part_collision = part_col_manager_i.in_collision_other(move_col_manager)
            if move_part_collision:
                disallowed_contacts = {
                    pair for pair in move_part_collision_names
                    if not any(name in support_mesh_names for name in pair)
                }
                if not allow_move_support_contact or disallowed_contacts:
                    if verbose:
                        names = disallowed_contacts if allow_move_support_contact else move_part_collision_names
                        print('collision detected: move part and part', sorted(names))
                    return True

            # check arm self-intersection (honor the buffered flag: a nearly straight
            # arm has non-adjacent links within the double buffer without real contact)
            if SELF_ARM_INTERSECT_CHECK:
                arm_col_manager_self = self.arm_col_manager_buffered if buffered else self.arm_col_manager
                _, objs_in_collision = arm_col_manager_self.in_collision_internal(return_names=True)
                for obj_pair in objs_in_collision:
                    if not self.arm_chain.check_colliding_links(obj_pair[0], obj_pair[1]): continue
                    if verbose:
                        print('collision detected: arm self-intersection')
                    return True

            # check dual-arm collision (honor the buffered flag so the unbuffered fallback
            # for tight start/goal configurations does not reject valid grasp pairs whose
            # real arm-arm clearance is below the double buffer)
            if other_col_manager_buffered is not None:
                if buffered:
                    other_cm, self_arm_cm, self_gripper_cm = other_col_manager_buffered, self.arm_col_manager_buffered, self.gripper_col_manager_buffered
                else:
                    other_cm, self_arm_cm, self_gripper_cm = other_col_manager, self.arm_col_manager, self.gripper_col_manager
                if verbose:
                    arm_hit, arm_names = other_cm.in_collision_other(self_arm_cm, return_names=True)
                    gripper_hit, gripper_names = other_cm.in_collision_other(self_gripper_cm, return_names=True)
                    if move_col_manager is not None:
                        move_hit, move_names = other_cm.in_collision_other(move_col_manager, return_names=True)
                    else:
                        move_hit, move_names = False, set()
                else:
                    arm_hit = other_cm.in_collision_other(self_arm_cm)
                    gripper_hit = other_cm.in_collision_other(self_gripper_cm)
                    move_hit = move_col_manager is not None and other_cm.in_collision_other(move_col_manager)
                    arm_names = gripper_names = move_names = set()
                if arm_hit or gripper_hit or move_hit:
                    if verbose:
                        print('collision detected: dual-arm', {
                            'arm': sorted(arm_names),
                            'gripper': sorted(gripper_names),
                            'move_part': sorted(move_names),
                        })
                    return True

            if verbose:
                print('no collision detected')

            return False

        def sample_fn():
            while True:
                q = self.arm_chain.sample_joint_angles_active()
                if not collision_fn(q):
                    return q

        def extend_fn(q1, q2):
            q_dist = distance_fn(q1, q2)
            num_steps_linear = int(np.ceil(q_dist / self.step_size))
            # Oversample the 30 Hz execution interpolation density. The former
            # distance-only rule could leave ~0.5 rad joint gaps and jump over
            # narrow collisions later revealed by trajectory interpolation.
            max_joint_delta = np.max(np.abs(np.asarray(q2) - np.asarray(q1)))
            num_steps_angular = int(np.ceil(max_joint_delta / 0.01))
            num_steps = max(num_steps_linear, num_steps_angular, self.min_num_steps)
            interpolated_qs = interpolate_qs(self.arm_type, q1, q2, num_steps)
            for i in range(num_steps):
                yield interpolated_qs[i + 1]
        
        return distance_fn, sample_fn, extend_fn, collision_fn

    def inverse_kinematics(self, pos, ori, q_init=None, n_restart=None, optimizer=None, regularization_parameter=None):
        if n_restart is None: n_restart = N_IK_RESTART
        if optimizer is None: optimizer = self.optimizer
        if q_init is None: q_init = self.arm_chain.active_to_full(self.arm_rest_q_active)
        q, success = self.arm_chain.inverse_kinematics(pos, ori, orientation_mode='all', initial_position=q_init, n_restart=n_restart, optimizer=optimizer, regularization_parameter=regularization_parameter)
        return q if success else None

    def inverse_kinematics_collision_free_with_grasp(self, pos, ori, move_pickup_mesh, gripper_pickup_transform, still_meshes, open_ratio, q_init=None, arm_chain_other=None, arm_q_other=None, open_ratio_other=None, has_ft_sensor_other=False, n_restart=3, n_restart_inner=None, optimizer=None, regularization_parameter=None, verbose=False):
        if optimizer is None: optimizer = self.optimizer
        success = False
        n_trial = 0
        _, _, _, collision_fn = self.get_fns(move_pickup_mesh, gripper_pickup_transform, still_meshes, open_ratio, arm_chain_other=arm_chain_other, arm_q_other=arm_q_other, open_ratio_other=open_ratio_other, has_ft_sensor_other=has_ft_sensor_other, verbose=False)
        while not success and n_trial < n_restart:
            q = self.inverse_kinematics(pos, ori, q_init=q_init, n_restart=n_restart_inner, optimizer=optimizer, regularization_parameter=regularization_parameter)
            if q is not None:
                q_active = self.arm_chain.active_from_full(q)
                if collision_fn(q_active):
                    msg = '[inverse_kinematics_collision_free_with_grasp] planned IK in collision'
                    msg += ', retrying' if n_trial + 1 < n_restart else ', failed'
                    if verbose: self.stamp.print(msg)
                else:
                    success = True
            n_trial += 1
            q_init = self.arm_chain.sample_joint_angles()
        return q if success else None

    def inverse_kinematics_collision_free(self, pos, ori, part_meshes, open_ratio, q_init=None, arm_chain_other=None, arm_q_other=None, open_ratio_other=None, has_ft_sensor_other=False, n_restart=3, n_restart_inner=None, optimizer=None, regularization_parameter=None, verbose=False):
        if optimizer is None: optimizer = self.optimizer
        return self.inverse_kinematics_collision_free_with_grasp(pos, ori, None, None, part_meshes, open_ratio, q_init, arm_chain_other, arm_q_other, open_ratio_other, has_ft_sensor_other, n_restart, n_restart_inner, optimizer, regularization_parameter, verbose)

    def plan_path_retract(self, q, collision_fn_clearance, retract, retract_delta, collision_fn_step=None, collision_report_fn=None, extra_clearance=1.0, max_steps=200):
        q_retract = q.copy()
        path_retract = [q_retract]
        delta = retract_delta
        cleared_distance = 0.0
        for _ in range(max_steps):
            q_retract_active = self.arm_chain.active_from_full(q_retract)
            is_clear = not collision_fn_clearance(q_retract_active)
            if is_clear and cleared_distance >= extra_clearance:
                return path_retract
            fk = self.arm_chain.forward_kinematics(q_retract)
            pos, ori = fk[:3, 3], fk[:3, :3]
            # regularize toward the current config so the solution stays on the same
            # IK branch: an unregularized restart can flip the elbow mid-retract and
            # produce a garbage path that never clears the collision
            q_new = self.inverse_kinematics(pos + retract * delta, ori, q_init=q_retract, optimizer='least_squares', regularization_parameter=1.0)
            if q_new is None:
                if delta > 0.05: # near a joint/workspace boundary, reduce the Cartesian increment down to 0.5 mm
                    delta /= 2
                    continue
                return None
            q_new_active = self.arm_chain.active_from_full(q_new)
            step_validator = collision_fn_clearance if is_clear else collision_fn_step
            if step_validator is not None:
                max_joint_delta = np.max(np.abs(q_new_active - q_retract_active))
                num_steps = max(int(np.ceil(max_joint_delta / 0.02)), 1)
                for q_step in interpolate_qs(self.arm_type, q_retract_active, q_new_active, num_steps)[1:]:
                    if step_validator(q_step):
                        if collision_report_fn is not None:
                            collision_report_fn(q_step)
                        return None
            q_retract = q_new
            path_retract.append(q_retract)
            if is_clear:
                cleared_distance += delta
        return None
    
    def plan_path_with_grasp(self, q_start, q_goal, move_pickup_mesh, gripper_pickup_transform, still_meshes, open_ratio, arm_chain_other=None, arm_q_other=None, open_ratio_other=None, has_ft_sensor_other=False, retract_start=None, retract_goal=None, retract_delta=0.5, max_speed=None, verbose=False, support_mesh_indices=None, gripper_target_mesh_indices=None):
        '''
        Plan arm reaching with moving part in held and a single gripper open ratio
        ----------------------------------
        q_start: start q of arm (full)
        q_goal: goal q of arm (full)
        move_pickup_mesh: mesh to move at pickup pose
        still_meshes: list of still meshes
        open_ratio: open ratio of gripper
        '''
        distance_fn, sample_fn, extend_fn, collision_fn = self.get_fns(move_pickup_mesh, gripper_pickup_transform, still_meshes, open_ratio, arm_chain_other=arm_chain_other, arm_q_other=arm_q_other, open_ratio_other=open_ratio_other, has_ft_sensor_other=has_ft_sensor_other, verbose=False, support_mesh_indices=support_mesh_indices, gripper_target_mesh_indices=gripper_target_mesh_indices)
        collision_fn_unbuffered = lambda q: collision_fn(q, buffered=False, move_ground_buffer=False)
        collision_fn_support = lambda q: collision_fn(q, buffered=False, move_ground_buffer=False, allow_move_support_contact=True)
        collision_fn_gripper_target = lambda q: collision_fn(q, buffered=False, move_ground_buffer=False, allow_gripper_target_contact=True)
        show_collision_debug = os.environ.get('FABRICA_SHOW_COLLISIONS') == '1'

        def report_endpoint_collision(q, label):
            if not verbose:
                return
            self.stamp.print(f'[plan_path_with_grasp] {label} collision details (buffered)')
            _, _, _, collision_fn_debug = self.get_fns(
                move_pickup_mesh, gripper_pickup_transform, still_meshes, open_ratio,
                arm_chain_other=arm_chain_other, arm_q_other=arm_q_other,
                open_ratio_other=open_ratio_other,
                has_ft_sensor_other=has_ft_sensor_other, verbose=True,
                support_mesh_indices=support_mesh_indices,
                gripper_target_mesh_indices=gripper_target_mesh_indices)
            collision_fn_debug(q, buffered=True)
            self.stamp.print(f'[plan_path_with_grasp] {label} collision details (exact)')
            collision_fn_debug(q, buffered=False, move_ground_buffer=False)

        def report_support_collision(q, label):
            if not verbose:
                return
            self.stamp.print(f'[plan_path_with_grasp] {label} exact collision details')
            _, _, _, collision_fn_debug = self.get_fns(
                move_pickup_mesh, gripper_pickup_transform, still_meshes, open_ratio,
                arm_chain_other=arm_chain_other, arm_q_other=arm_q_other,
                open_ratio_other=open_ratio_other,
                has_ft_sensor_other=has_ft_sensor_other, verbose=True,
                support_mesh_indices=support_mesh_indices,
                gripper_target_mesh_indices=gripper_target_mesh_indices)
            collision_fn_debug(
                q, buffered=False, move_ground_buffer=False,
                allow_move_support_contact=True)

        path_start_retract = []
        q_start_active = self.arm_chain.active_from_full(q_start)
        start_buffered_collision = collision_fn(q_start_active)
        start_exact_collision = collision_fn_unbuffered(q_start_active)
        start_support_only = (
            start_exact_collision
            and move_pickup_mesh is not None
            and bool(support_mesh_indices)
            and not collision_fn_support(q_start_active)
        )
        start_gripper_target_only = (
            start_exact_collision
            and bool(gripper_target_mesh_indices)
            and not collision_fn_gripper_target(q_start_active)
        )
        if start_buffered_collision:
            if verbose:
                self.stamp.print('[plan_path_with_grasp] start is within buffer')
                report_endpoint_collision(q_start_active, 'start')
            if start_exact_collision and not (start_support_only or start_gripper_target_only):
                if verbose: self.stamp.print('[plan_path_with_grasp] start intersects exact geometry')
                return None
            if retract_start is not None:
                if start_support_only:
                    start_step_collision_fn = collision_fn_support
                elif start_gripper_target_only:
                    start_step_collision_fn = collision_fn_gripper_target
                else:
                    start_step_collision_fn = collision_fn_unbuffered
                path_start_retract = self.plan_path_retract(
                    q_start, collision_fn, retract_start, retract_delta,
                    collision_fn_step=start_step_collision_fn,
                    collision_report_fn=lambda q: report_support_collision(q, 'start retract'))
                if path_start_retract is None:
                    if verbose: self.stamp.print('[plan_path_with_grasp] failed to plan collision-free start retract')
                    return None
                path_start_retract = [self.arm_chain.active_from_full(q) for q in path_start_retract]
                q_start_active = path_start_retract[-1]
            elif start_exact_collision:
                if verbose: self.stamp.print('[plan_path_with_grasp] exact support contact requires a start retract')
                return None

        path_goal_retract = []
        q_goal_active = self.arm_chain.active_from_full(q_goal)
        goal_buffered_collision = collision_fn(q_goal_active)
        goal_exact_collision = collision_fn_unbuffered(q_goal_active)
        goal_support_only = (
            goal_exact_collision
            and move_pickup_mesh is not None
            and bool(support_mesh_indices)
            and not collision_fn_support(q_goal_active)
        )
        goal_gripper_target_only = (
            goal_exact_collision
            and bool(gripper_target_mesh_indices)
            and not collision_fn_gripper_target(q_goal_active)
        )
        if goal_buffered_collision:
            if verbose:
                self.stamp.print('[plan_path_with_grasp] goal is within buffer')
                report_endpoint_collision(q_goal_active, 'goal')
            if goal_exact_collision and not (goal_support_only or goal_gripper_target_only):
                if verbose: self.stamp.print('[plan_path_with_grasp] goal intersects exact geometry')
                return None
            if retract_goal is not None:
                if goal_support_only:
                    goal_step_collision_fn = collision_fn_support
                elif goal_gripper_target_only:
                    goal_step_collision_fn = collision_fn_gripper_target
                else:
                    goal_step_collision_fn = collision_fn_unbuffered
                retract_goal_candidates = [np.asarray(retract_goal)]
                # If an exact-clear endpoint is only buffer-tight, its nominal
                # separation vector can still run into the other arm just beyond
                # the waypoint. Try fully checked local clearance alternatives.
                # Do not do this for intentional support/contact endpoints, whose
                # approach direction is part of the task semantics.
                if not goal_exact_collision:
                    goal_fk = self.arm_chain.forward_kinematics(q_goal)
                    tool_back_axis = 0 if self.arm_type == 'ur5e' else 2
                    tool_back = -goal_fk[:3, tool_back_axis]
                    retract_goal_candidates.extend([
                        tool_back,
                        np.array([0.0, -1.0, 0.0]),
                        np.array([0.0, 1.0, 0.0]),
                        np.array([1.0, 0.0, 0.0]),
                        np.array([-1.0, 0.0, 0.0]),
                        np.array([0.0, 0.0, 1.0]),
                    ])
                path_goal_retract = None
                used_retract_goal = None
                seen_retract_goal_candidates = []
                for retract_goal_candidate in retract_goal_candidates:
                    retract_goal_candidate = retract_goal_candidate / np.linalg.norm(retract_goal_candidate)
                    if any(np.allclose(retract_goal_candidate, prior, atol=1e-6) for prior in seen_retract_goal_candidates):
                        continue
                    seen_retract_goal_candidates.append(retract_goal_candidate)
                    path_goal_retract = self.plan_path_retract(
                        q_goal, collision_fn, retract_goal_candidate, retract_delta,
                        collision_fn_step=goal_step_collision_fn,
                        collision_report_fn=None)
                    if path_goal_retract is not None:
                        used_retract_goal = retract_goal_candidate
                        break
                if path_goal_retract is None:
                    if verbose:
                        report_support_collision(self.arm_chain.active_from_full(q_goal), 'goal retract')
                    if verbose: self.stamp.print('[plan_path_with_grasp] failed to plan collision-free goal retract')
                    return None
                if verbose and not np.allclose(used_retract_goal, retract_goal_candidates[0], atol=1e-6):
                    self.stamp.print(f'[plan_path_with_grasp] selected alternate goal clearance direction {used_retract_goal.tolist()}')
                path_goal_retract = [self.arm_chain.active_from_full(q) for q in path_goal_retract]
                q_goal_active = path_goal_retract[-1]
            elif goal_exact_collision:
                if verbose: self.stamp.print('[plan_path_with_grasp] exact support contact requires a goal retract')
                return None

        if collision_fn(q_start_active) or collision_fn(q_goal_active):
            collision_fn_new = collision_fn_unbuffered
            assert not collision_fn_new(q_start_active), f'[plan_path_with_grasp] start in collision even without buffer'
            assert not collision_fn_new(q_goal_active), f'[plan_path_with_grasp] goal in collision even without buffer'
        else:
            collision_fn_new = collision_fn
        
        # path = rrt_star(q_start_active, q_goal_active, distance_fn, sample_fn, extend_fn, collision_fn_new, radius=5.0, max_iterations=10, informed=False, early_terminate=True, verbose=verbose)
        path = rrt_connect(q_start_active, q_goal_active, distance_fn, sample_fn, extend_fn, collision_fn_new, max_iterations=1000)
        if path is None:
            if verbose:
                self.stamp.print('[plan_path_with_grasp] failed to plan path')
                if show_collision_debug:
                    self.visualize_meshes(q_start, open_ratio, move_pickup_mesh, gripper_pickup_transform, still_meshes, arm_chain_other, arm_q_other, open_ratio_other, has_ft_sensor_other, buffered=True)
                    self.visualize_meshes(q_goal, open_ratio, move_pickup_mesh, gripper_pickup_transform, still_meshes, arm_chain_other, arm_q_other, open_ratio_other, has_ft_sensor_other, buffered=True)
            return None
        if verbose: self.stamp.print(f'[plan_path_with_grasp] path planned (len: {len(path)})')

        rrt_path = [np.asarray(q).copy() for q in path]
        smoothed_path = smooth_path(path, extend_fn, collision_fn_new, distance_fn, cost_fn=None, sample_fn=sample_fn, max_iterations=1000, max_time=120, tolerance=1e-5)
        smoothed_path.insert(0, q_start_active)
        using_smoothed_path = False
        if any(collision_fn_new(q) for q in smoothed_path):
            # Some legacy smoothing results cut a collision corner even though the
            # underlying RRT-Connect path was valid. Preserve feasibility first.
            path = [q_start_active] + rrt_path
            if any(collision_fn_new(q) for q in path):
                if verbose: self.stamp.print('[plan_path_with_grasp] raw RRT path in collision')
                return None
            if verbose: self.stamp.print(f'[plan_path_with_grasp] smoothing rejected; using raw path (len: {len(path)})')
        else:
            path = smoothed_path
            using_smoothed_path = True
            if verbose: self.stamp.print(f'[plan_path_with_grasp] path smoothed (len: {len(path)})')

        if len(path_start_retract) > 0:
            path_start_retract = interpolate_arm_path(self.arm_type, path_start_retract, distance_fn, max_lin_speed=max_speed / 3).tolist()
            if start_support_only:
                start_validator = collision_fn_support
            elif start_gripper_target_only:
                start_validator = collision_fn_gripper_target
            else:
                start_validator = collision_fn_unbuffered
            if any(start_validator(q) for q in path_start_retract):
                if verbose: self.stamp.print('[plan_path_with_grasp] interpolated start retract in collision')
                return None
        if len(path_goal_retract) > 0:
            path_goal_retract = interpolate_arm_path(self.arm_type, path_goal_retract, distance_fn, max_lin_speed=max_speed / 3).tolist()
            if goal_support_only:
                goal_validator = collision_fn_support
            elif goal_gripper_target_only:
                goal_validator = collision_fn_gripper_target
            else:
                goal_validator = collision_fn_unbuffered
            if any(goal_validator(q) for q in path_goal_retract):
                if verbose: self.stamp.print('[plan_path_with_grasp] interpolated goal retract in collision')
                return None
        path = interpolate_arm_path(self.arm_type, path, distance_fn, max_lin_speed=max_speed).tolist()
        colliding_path_index = next((i for i, q in enumerate(path) if collision_fn_new(q)), None)
        if colliding_path_index is not None and using_smoothed_path:
            # Dense execution-time interpolation can expose a very narrow corner
            # skipped by the smoother's waypoint-only result. The RRT edges were
            # generated with the stricter 0.01 rad sampler, so try that preserved
            # path before declaring the motion infeasible.
            raw_path = [q_start_active] + rrt_path
            raw_path = interpolate_arm_path(self.arm_type, raw_path, distance_fn, max_lin_speed=max_speed).tolist()
            raw_collision_index = next((i for i, q in enumerate(raw_path) if collision_fn_new(q)), None)
            if raw_collision_index is None:
                path = raw_path
                colliding_path_index = None
                if verbose: self.stamp.print(f'[plan_path_with_grasp] dense smoothing check rejected; using raw path (len: {len(path)})')
        if colliding_path_index is not None:
            if verbose:
                self.stamp.print(f'[plan_path_with_grasp] interpolated path in collision at {colliding_path_index}/{len(path) - 1}')
                report_endpoint_collision(path[colliding_path_index], 'interpolated path')
            return None
        if verbose: self.stamp.print(f'[plan_path_with_grasp] path interpolated (len: {len(path)}, collision: False)')

        path = path_start_retract + path + path_goal_retract[::-1]
        path = [self.arm_chain.active_to_full(q) for q in path]
        return path

    def plan_path(self, q_start, q_goal, part_meshes, open_ratio, arm_chain_other=None, arm_q_other=None, open_ratio_other=None, has_ft_sensor_other=False, retract_start=None, retract_goal=None, retract_delta=0.5, max_speed=None, verbose=False, gripper_target_mesh_indices=None):
        '''
        Plan arm reaching/retracting with no part in held
        '''
        return self.plan_path_with_grasp(q_start, q_goal, move_pickup_mesh=None, gripper_pickup_transform=None, still_meshes=part_meshes, open_ratio=open_ratio, 
                                         arm_chain_other=arm_chain_other, arm_q_other=arm_q_other, open_ratio_other=open_ratio_other, has_ft_sensor_other=has_ft_sensor_other, 
                                         retract_start=retract_start, retract_goal=retract_goal, retract_delta=retract_delta, max_speed=max_speed, verbose=verbose,
                                         gripper_target_mesh_indices=gripper_target_mesh_indices)
    
    def plan_path_switch(self, q_start, q_goal, part_meshes, open_ratio, open_ratio_next, arm_chain_other=None, arm_q_other=None, open_ratio_other=None, has_ft_sensor_other=False, retract_start=None, retract_goal=None, retract_delta=0.5, max_speed=None, verbose=False, resolve_goal_ik=False, return_goal=False, gripper_target_mesh_indices=None):
        '''
        Plan arm switching with no part in held
        '''
        # Always travel at the wider of the two jaw states. If the next state is
        # wider, change the gripper before the arm moves; if it is narrower,
        # move first and narrow only after reaching the pickup pose.
        open_ratio_transport = max(open_ratio, open_ratio_next)
        if resolve_goal_ik:
            _, _, _, goal_collision_fn = self.get_fns(
                None, None, part_meshes, open_ratio_transport,
                arm_chain_other=arm_chain_other, arm_q_other=arm_q_other,
                open_ratio_other=open_ratio_other,
                has_ft_sensor_other=has_ft_sensor_other, buffered=False,
                verbose=False,
                gripper_target_mesh_indices=gripper_target_mesh_indices)
            q_goal_active = self.arm_chain.active_from_full(q_goal)
            allow_target_contact = bool(gripper_target_mesh_indices)
            if goal_collision_fn(
                q_goal_active, buffered=False, move_ground_buffer=False,
                allow_gripper_target_contact=allow_target_contact,
            ):
                goal_pose = self.arm_chain.forward_kinematics(q_goal)
                resolved_goal = None
                for _ in range(100):
                    q_candidate = self.inverse_kinematics(
                        goal_pose[:3, 3], goal_pose[:3, :3],
                        q_init=self.arm_chain.sample_joint_angles(),
                        n_restart=1, optimizer='least_squares',
                        regularization_parameter=1.0)
                    if q_candidate is None:
                        continue
                    q_candidate_active = self.arm_chain.active_from_full(q_candidate)
                    if not goal_collision_fn(
                        q_candidate_active, buffered=False,
                        move_ground_buffer=False,
                        allow_gripper_target_contact=allow_target_contact,
                    ):
                        resolved_goal = q_candidate
                        break
                if resolved_goal is None:
                    if verbose: self.stamp.print('[plan_path_switch] no collision-free IK branch for goal pose')
                    if return_goal:
                        return None, None, q_goal
                    return None, None
                q_goal = resolved_goal
                if verbose: self.stamp.print('[plan_path_switch] selected alternate collision-free IK branch for goal pose')
        path = self.plan_path(q_start, q_goal, part_meshes, open_ratio=open_ratio_transport,
                                         arm_chain_other=arm_chain_other, arm_q_other=arm_q_other, open_ratio_other=open_ratio_other, has_ft_sensor_other=has_ft_sensor_other, 
                                         retract_start=retract_start, retract_goal=retract_goal, retract_delta=retract_delta, max_speed=max_speed, verbose=verbose,
                                         gripper_target_mesh_indices=gripper_target_mesh_indices)
        if path is None:
            if return_goal:
                return None, None, q_goal
            return None, None
        if open_ratio < open_ratio_next:
            result = ([], path)
        else:
            result = (path, [])
        if return_goal:
            return *result, q_goal
        return result

    def plan_path_straight(self, q_start, q_goal, open_ratio, max_speed=None, sanity_check=True, verbose=False):
        '''
        Plan straight path between start and goal (assume start and goal IK are feasible and no collision in between)
        '''
        q_start_active, q_goal_active = self.arm_chain.active_from_full(q_start), self.arm_chain.active_from_full(q_goal)
        pose_start, pose_goal = self.arm_chain.forward_kinematics_active(q_start_active, full_kinematics=False), self.arm_chain.forward_kinematics_active(q_goal_active, full_kinematics=False)
        
        # plan path
        num_steps = max(int(np.linalg.norm(pose_start[:3, 3] - pose_goal[:3, 3]) / self.step_size), 1)
        pose_path = interpolate_transformations(pose_start, pose_goal, num_steps)
        path = []
        for pose in pose_path:
            pos, ori = pose[:3, 3], pose[:3, :3]
            q = self.inverse_kinematics(pos, ori, q_init=q_start if len(path) == 0 else path[-1])
            if q is None:
                if verbose:
                    self.stamp.print('[plan_path_straight] failed to plan path')
                    if os.environ.get('FABRICA_SHOW_COLLISIONS') == '1':
                        self.visualize_meshes(q_start, open_ratio)
                        self.visualize_meshes(q_goal, open_ratio)
                return None 
            path.append(q)
        path = [self.arm_chain.active_from_full(q) for q in path]
        if verbose: self.stamp.print(f'[plan_path_straight] path planned (len: {len(path)})')

        # sanity check
        distance_fn, _, _, collision_fn = self.get_fns(None, None, [], open_ratio, buffered=False, verbose=False)
        in_collision = False
        if sanity_check:
            for q in path:
                if collision_fn(q):
                    in_collision = True
            if in_collision:
                if verbose:
                    self.stamp.print('[plan_path_straight] path in collision')
                    if os.environ.get('FABRICA_SHOW_COLLISIONS') == '1':
                        self.visualize_meshes(q_start, open_ratio)
                        self.visualize_meshes(q_goal, open_ratio)
                return None

        # interpolate path (TODO: needed?)
        path = interpolate_arm_path(self.arm_type, path, distance_fn, max_lin_speed=max_speed)
        if verbose: self.stamp.print(f'[plan_path_straight] path interpolated (len: {len(path)}, collision: {in_collision})')

        path = [self.arm_chain.active_to_full(q) for q in path]
        return path
