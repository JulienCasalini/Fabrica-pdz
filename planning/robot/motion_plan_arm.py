import os
import sys

project_base_dir = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..'))
sys.path.append(project_base_dir)

import contextlib
import random
import time

import numpy as np
import trimesh
import os
from scipy.spatial.transform import Rotation as R, Slerp

from assets.transform import get_transform_matrix_quat
from planning.path.rrt_connect import rrt_connect
from planning.path.rrt_star import rrt_star
from planning.path.meta import direct_path
from planning.path.smoothing import smooth_path
from planning.path.stomp import stomp_optimize, resample_path
from planning.robot.util_arm import get_gripper_pos_quat_from_arm_q, get_ik_target_orientation, get_gripper_basis_directions
from planning.robot.geometry import load_arm_meshes, load_gripper_meshes, transform_arm_meshes, transform_gripper_meshes, get_arm_meshes_transforms, get_gripper_meshes_transforms, get_buffered_arm_meshes, get_buffered_gripper_meshes, get_buffered_meshes, get_gripper_grasp_base_offset
from planning.robot.manipulability import try_build_metric
from planning import config as _cfg
from utils.common import TimeStamp


DUAL_ARM_COL_CHECK = True
SELF_ARM_INTERSECT_CHECK = True
MAX_LIN_SPEED = 5 # cm/s
MAX_ANG_SPEED = 1 # rad/s
N_IK_RESTART = 20 # chain's default is 3

# Base offset for the singularity-aware RRT re-plan's frozen global-RNG seed
# (see _global_rng_frozen). The concrete per-attempt seed is derived from the
# per-segment private Generator so it stays reproducible without touching the
# global stream that the rest of run_motion_plan relies on.
STOMP_REPLAN_RNG_SPAN = 1 << 20

# Guard for the transport-inflation denominator: below this joint distance the
# endpoints are effectively coincident and the ratio is meaningless (plan
# "Metrics": denominators guarded when d_direct < 0.3 rad).
_TRANSPORT_D_DIRECT_EPS = 0.3


@contextlib.contextmanager
def _global_rng_frozen(seed):
    """Run a block with `np.random` / `random` seeded to `seed`, then restore.

    rrt_connect / sample_fn / smooth_path draw from the global numpy and stdlib
    RNGs. Wrapping each re-plan attempt in this context makes the attempt
    reproducible while leaving both global streams byte-identical for the rest of
    run_motion_plan, so every non-flagged segment is unchanged vs today.
    """
    np_state = np.random.get_state()
    py_state = random.getstate()
    np.random.seed(int(seed) & 0xFFFFFFFF)
    random.seed(int(seed))
    try:
        yield
    finally:
        np.random.set_state(np_state)
        random.setstate(py_state)


def _workspace_path_length(distance_fn, path):
    path = np.asarray(path, dtype=float)
    return float(sum(
        distance_fn(path[i - 1], path[i]) for i in range(1, len(path))
    ))


def _joint_path_length(path):
    path = np.asarray(path, dtype=float)
    return float(np.sum(np.linalg.norm(np.diff(path, axis=0), axis=1)))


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
        # Manipulability metric for the transport singularity recovery. None when
        # pinocchio is unavailable or the arm is not the KUKA -> recovery is a
        # no-op and plan_path* behave exactly as before.
        self._metric = try_build_metric(self.arm_type, char_length_m=_cfg.STOMP_CHAR_LENGTH_M)
        self._last_recovery_stats = None
        self._last_repair_stats = None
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

    def get_fns(self, move_pickup_mesh, gripper_pickup_transform, still_meshes, open_ratio, arm_chain_other=None, arm_q_other=None, open_ratio_other=None, has_ft_sensor_other=False, buffered=True, verbose=False, support_mesh_indices=None, gripper_target_mesh_indices=None, transport_js_blend=False):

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

        # Phase 1 (transport trajectory repair): blend a joint-space term into
        # the otherwise pure-workspace metric so RRT-Connect / smooth_path stop
        # treating configs several radians apart in a low-leverage joint (wrist
        # roll A7) as "near". Scoped to transport planning (get_fns caller passes
        # transport_js_blend=True); switch / straight / IK-collision-free paths
        # keep the exact current metric. beta == 0.0 -> byte-identical to today,
        # so the wrapper is skipped entirely in that case.
        _js_beta = float(_cfg.TRANSPORT_JS_DISTANCE_BETA)
        if transport_js_blend and _js_beta > 0.0:
            _js_ws_fn = distance_fn
            _js_w = np.asarray(_cfg.TRANSPORT_JS_DISTANCE_WEIGHTS, dtype=float)
            _js_scale = float(_cfg.TRANSPORT_JS_DISTANCE_SCALE_CM_PER_RAD)

            def distance_fn(q1, q2, use_all_joints=True, average=True):
                ws = _js_ws_fn(q1, q2, use_all_joints=use_all_joints, average=average)
                dq = np.asarray(q2, dtype=float) - np.asarray(q1, dtype=float)
                w = _js_w[:len(dq)] if _js_w.shape[0] >= len(dq) else np.ones(len(dq))
                js = float(np.linalg.norm(w * dq))
                return (1.0 - _js_beta) * ws + _js_beta * (_js_scale * js)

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

    def reconcile_ik(self, pos, ori, q_ref_full, move_pickup_mesh, gripper_pickup_transform,
                     still_meshes, open_ratio, *, arm_chain_other=None, arm_q_other=None,
                     open_ratio_other=None, has_ft_sensor_other=False, rng=None, n_random=None,
                     support_mesh_indices=None, gripper_target_mesh_indices=None):
        """Re-solve a goal *pose* seeded from ``q_ref_full`` and return the
        closest collision-free same-pose FULL config, or ``None``.

        Phase 2 of the transport trajectory repair: the RRT goal for a transport
        segment is replaced with this reconciled config so the planner is not
        forced to unwind a gratuitous IK-branch flip between two close Cartesian
        endpoints. ``pos`` / ``ori`` are in the same units / frame as
        ``arm_chain.forward_kinematics`` (centimetres). ``rng`` MUST be a private
        ``np.random.Generator`` - never the global stream.
        """
        if rng is None:
            rng = np.random.default_rng(0)
        if n_random is None:
            n_random = int(_cfg.TRANSPORT_BRANCH_RECONCILE_SEEDS)

        _, _, _, collision_fn = self.get_fns(
            move_pickup_mesh, gripper_pickup_transform, still_meshes, open_ratio,
            arm_chain_other=arm_chain_other, arm_q_other=arm_q_other,
            open_ratio_other=open_ratio_other, has_ft_sensor_other=has_ft_sensor_other,
            verbose=False, support_mesh_indices=support_mesh_indices,
            gripper_target_mesh_indices=gripper_target_mesh_indices)

        q_ref_full = np.asarray(q_ref_full, dtype=float)
        q_ref_active = np.asarray(self.arm_chain.active_from_full(q_ref_full), dtype=float)
        bounds = np.asarray(self.arm_chain.get_active_link_bounds(), dtype=float)
        lower, upper = bounds[:, 0], bounds[:, 1]
        n = len(q_ref_active)
        tgt_pos = np.asarray(pos, dtype=float)
        tgt_rot = np.asarray(ori, dtype=float)

        def _clip_active_to_full(cand_active):
            return self.arm_chain.active_to_full(np.clip(cand_active, lower, upper))

        # deterministic structured seeds ...
        seeds = [q_ref_full]
        for reg in (0.3, 1.0, 3.0):
            q = self.inverse_kinematics(tgt_pos, tgt_rot, q_init=q_ref_full,
                                        optimizer='least_squares', regularization_parameter=reg)
            if q is not None:
                seeds.append(np.asarray(q, dtype=float))
        for j in range(n):
            for sgn in (np.pi, -np.pi):
                cand = q_ref_active.copy()
                cand[j] += sgn
                if lower[j] <= cand[j] <= upper[j]:
                    seeds.append(self.arm_chain.active_to_full(cand))
        for a, b in ((1, 3), (2, 4), (3, 5), (4, 6), (2, 6)):
            if a >= n or b >= n:
                continue
            for sa in (np.pi, -np.pi):
                for sb in (np.pi, -np.pi):
                    cand = q_ref_active.copy()
                    cand[a] += sa
                    cand[b] += sb
                    if lower[a] <= cand[a] <= upper[a] and lower[b] <= cand[b] <= upper[b]:
                        seeds.append(self.arm_chain.active_to_full(cand))
        # ... plus private-rng random restarts (never the global stream)
        for _ in range(int(n_random)):
            seeds.append(_clip_active_to_full(q_ref_active + rng.uniform(-0.1, 0.1, size=n)))

        best_q, best_d = None, np.inf
        for q_seed in seeds:
            q = self.inverse_kinematics(tgt_pos, tgt_rot, q_init=np.asarray(q_seed, dtype=float),
                                        optimizer='least_squares', regularization_parameter=1.0)
            if q is None:
                continue
            q = np.asarray(q, dtype=float)
            q_active = np.asarray(self.arm_chain.active_from_full(q), dtype=float)
            if np.any(q_active < lower - 1e-9) or np.any(q_active > upper + 1e-9):
                continue
            fk = self.arm_chain.forward_kinematics(self.arm_chain.active_to_full(q_active))
            if np.linalg.norm(fk[:3, 3] - tgt_pos) > 1e-3:            # < 1e-3 cm
                continue
            if 1.0 - np.trace(fk[:3, :3].T @ tgt_rot) / 3.0 > 1e-4:   # < 1e-4 rot
                continue
            if collision_fn(q_active):
                continue
            d = float(np.linalg.norm(q_active - q_ref_active))
            if d < best_d:
                best_q, best_d = q, d
        return best_q

    def _insertion_still_consistent(self, q_pre_alt, q_inserted_orig, open_ratio,
                                    orig_assembly_min_sigma=None, tol_rad=1e-2,
                                    max_speed=None):
        """Trial-simulate the straight-line insertion from a rebranched
        pre-insertion config.

        For a pickup->assembly transport the goal is the pre-insertion config and
        the *next* command is an ``assembly`` run by ``plan_path_straight`` to the
        original inserted config, solving IK step-by-step seeded from the start.
        Rebranching the start can make that move end on a different inserted
        branch, cross a singularity, or fail - which breaks the dense insertion
        replay keyed to the original inserted config. Returns True only if the
        trial still reaches the same inserted branch (and, when a metric and a
        baseline are given, does not badly worsen the min manipulability).
        """
        trial = self.plan_path_straight(q_pre_alt, q_inserted_orig, open_ratio,
                                        max_speed=max_speed or MAX_LIN_SPEED,
                                        sanity_check=False, verbose=False)
        if trial is None:
            return False
        q_end = np.asarray(self.arm_chain.active_from_full(np.asarray(trial[-1], dtype=float)), dtype=float)
        q_tgt = np.asarray(self.arm_chain.active_from_full(np.asarray(q_inserted_orig, dtype=float)), dtype=float)
        if np.max(np.abs(q_end - q_tgt)) >= tol_rad:
            return False
        if orig_assembly_min_sigma is not None and getattr(self, '_metric', None) is not None:
            trial_active = np.asarray(
                [self.arm_chain.active_from_full(np.asarray(q, dtype=float)) for q in trial], dtype=float)
            if float(self._metric.sigma_min_path(trial_active).min()) < 0.9 * orig_assembly_min_sigma:
                return False
        return True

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
    
    def _make_stomp_cost_state_fn(self, collision_fn, distance_fn,
                                  length_weight=None, singularity_weight=None):
        """Build the per-state cost for the STOMP polish (plan Section 6.1).

        `collision_fn` is the RAW get_fns collision_fn (kwarg-capable), NOT one
        of the pre-bound lambdas. Closes over the arm's active joint bounds and
        the manipulability metric. ``length_weight`` / ``singularity_weight``
        override ``STOMP_W_LENGTH`` / ``STOMP_W_SINGULARITY`` - the transport
        inflation mode (Phase 4) passes a length-dominant pair so the polish
        actually deflates the path instead of chasing conditioning.
        """
        metric = self._metric
        bounds = np.asarray(self.arm_chain.get_active_link_bounds(), dtype=float)
        lower, upper = bounds[:, 0], bounds[:, 1]
        c = _cfg
        w_length = c.STOMP_W_LENGTH if length_weight is None else float(length_weight)
        w_sing = c.STOMP_W_SINGULARITY if singularity_weight is None else float(singularity_weight)

        def cost_state_fn(theta):
            theta = np.asarray(theta, dtype=float)
            n = len(theta)
            out = np.zeros(n)
            for i, q in enumerate(theta):
                ci = 0.0
                if collision_fn(q, buffered=False, move_ground_buffer=False):
                    ci += c.STOMP_C_COLLISION
                elif collision_fn(q, buffered=True):
                    ci += c.STOMP_C_BUFFER
                s = metric.sigma_min(q)
                ci += w_sing * max(0.0, c.STOMP_SIGMA_TARGET - s) ** 2
                ci += c.STOMP_C_LIMIT * float(
                    np.sum(np.maximum(lower - q, 0.0) + np.maximum(q - upper, 0.0))
                )
                out[i] = ci
            # local path-length term (workspace metric), one-sided at the ends
            d = np.array([
                distance_fn(theta[i - 1], theta[i]) for i in range(1, n)
            ])
            li = np.zeros(n)
            li[0] = d[0]
            li[-1] = d[-1]
            li[1:-1] = 0.5 * (d[:-1] + d[1:])
            out += w_length * li
            return out

        return cost_state_fn

    def recover_transport_path(self, path_active, q_start_active, q_goal_active,
                               distance_fn, sample_fn, extend_fn,
                               collision_fn, collision_fn_validate, rng,
                               deadline, max_speed=None, verbose=False,
                               inflation_mode=False, d_direct=None):
        """Bounded two-stage singularity recovery for one transport segment.

        Returns ``(path_active, changed, stats)``. When ``changed`` is False the
        returned path IS the input seed (endpoints and all). Any changed path is
        collision-free under ``collision_fn_validate`` at ``max_speed`` density,
        has strictly higher ``min sigma_min`` than the seed, and is at most
        ``STOMP_LEN_TOL`` longer (workspace metric). Segment endpoints are never
        moved. See docs/stomp_transport_optimization_plan.md.

        ``inflation_mode`` (Phase 4 of the transport trajectory repair) switches
        to a distinct behaviour for segments whose seed joint path is far longer
        than the endpoints justify but which are NOT near-singular: the
        singularity gate / no-sigma-collapse early-out / stage-1 replan are all
        bypassed, the STOMP polish runs length-dominant, and acceptance is on a
        joint-length reduction (>= ``TRANSPORT_REPLAN_MIN_GAIN``) that never
        trades length for conditioning (``cand_sig >= 0.9 * seed_min_sig``). The
        singularity path is bit-for-bit unchanged when ``inflation_mode`` is
        False.
        """
        c = _cfg
        metric = self._metric
        stats = {
            "enabled": metric is not None,
            "gate_tripped": False,
            "skip_reason": None,
            "replan_attempts": 0,
            "accepted_stage": "none",
            "inflation_mode": bool(inflation_mode),
            "seed_inflation": None,
            "seed_min_inv_condition": None,
            "seed_min_sigma_min": None,
            "final_min_inv_condition": None,
            "final_min_sigma_min": None,
            "seed_len_ws": None,
            "final_len_ws": None,
            "seed_len_js": None,
            "final_len_js": None,
            "wall_time": 0.0,
        }
        t0 = time.time()
        seed = [np.asarray(q, dtype=float) for q in path_active]

        def densify(path):
            return interpolate_arm_path(
                self.arm_type, np.asarray(path, dtype=float), distance_fn,
                max_lin_speed=max_speed or MAX_LIN_SPEED,
            )

        def finish(accepted, changed, stage):
            accepted = [np.asarray(q, dtype=float) for q in accepted]
            accepted[0] = np.asarray(q_start_active, dtype=float)
            accepted[-1] = np.asarray(q_goal_active, dtype=float)
            dense = densify(accepted)
            stats["accepted_stage"] = stage
            stats["final_min_inv_condition"] = float(metric.inv_condition_path(dense).min())
            stats["final_min_sigma_min"] = float(metric.sigma_min_path(dense).min())
            stats["final_len_ws"] = _workspace_path_length(distance_fn, accepted)
            stats["final_len_js"] = _joint_path_length(accepted)
            stats["wall_time"] = round(time.time() - t0, 3)
            return accepted, changed, stats

        if metric is None:
            return seed, False, stats

        dense_seed = densify(seed)
        seed_inv = metric.inv_condition_path(dense_seed)
        seed_sig = metric.sigma_min_path(dense_seed)
        seed_min_inv = float(seed_inv.min())
        seed_min_sig = float(seed_sig.min())
        seed_len_ws = _workspace_path_length(distance_fn, seed)
        seed_len_js = _joint_path_length(seed)
        seed_inflation = (
            seed_len_js / max(float(d_direct), _TRANSPORT_D_DIRECT_EPS)
            if d_direct is not None else None
        )
        stats.update(
            seed_min_inv_condition=seed_min_inv,
            seed_min_sigma_min=seed_min_sig,
            seed_len_ws=seed_len_ws,
            seed_len_js=seed_len_js,
            seed_inflation=seed_inflation,
        )

        # --- transport inflation mode (Phase 4) ---------------------------
        # A long joint path between close endpoints that is NOT near-singular:
        # skip the singularity gate / stage-1 replan entirely and run a
        # length-dominant STOMP polish, accepted only on a real joint-length
        # reduction that does not worsen conditioning.
        if inflation_mode:
            stats["gate_tripped"] = True
            stomp_path = None
            stomp_info = None
            if time.time() < deadline:
                theta0 = resample_path(np.asarray(seed, dtype=float), c.STOMP_N_TIMESTEPS)
                theta0[0] = np.asarray(q_start_active, dtype=float)
                theta0[-1] = np.asarray(q_goal_active, dtype=float)
                limits = np.asarray(self.arm_chain.get_active_link_bounds(), dtype=float)
                cost_state_fn = self._make_stomp_cost_state_fn(
                    collision_fn, distance_fn,
                    length_weight=c.STOMP_W_LENGTH * 10.0)
                stomp_path, stomp_info = stomp_optimize(
                    theta0, cost_state_fn, c.STOMP_NOISE_STDDEV, rng,
                    n_rollouts=c.STOMP_N_ROLLOUTS, n_iterations=c.STOMP_N_ITERATIONS,
                    lambda_=c.STOMP_LAMBDA,
                    max_seconds=max(deadline - time.time(), 0.0),
                    joint_limits=limits, convergence_tol=c.STOMP_CONVERGENCE_TOL,
                    verbose=verbose,
                )
                stomp_path = np.asarray(stomp_path, dtype=float)
                stomp_path[0] = np.asarray(q_start_active, dtype=float)
                stomp_path[-1] = np.asarray(q_goal_active, dtype=float)
            stats["stomp"] = stomp_info
            if stomp_path is None:
                return finish(seed, False, "none")
            dense_c = densify(stomp_path)
            if any(collision_fn_validate(q) for q in dense_c):
                if verbose:
                    self.stamp.print("[recover_transport] inflation-mode STOMP rejected: plain collision")
                return finish(seed, False, "none")
            cand_len_js = _joint_path_length(stomp_path)
            cand_sig = float(metric.sigma_min_path(dense_c).min())
            if cand_sig < 0.9 * seed_min_sig:
                if verbose:
                    self.stamp.print("[recover_transport] inflation-mode STOMP rejected: conditioning drop")
                return finish(seed, False, "none")
            if cand_len_js >= seed_len_js * (1.0 - c.TRANSPORT_REPLAN_MIN_GAIN):
                if verbose:
                    self.stamp.print(
                        f"[recover_transport] inflation-mode STOMP rejected: joint length "
                        f"{cand_len_js:.3f} vs seed {seed_len_js:.3f}")
                return finish(seed, False, "none")
            if verbose:
                self.stamp.print(
                    f"[recover_transport] inflation-mode accepted: joint length "
                    f"{seed_len_js:.3f} -> {cand_len_js:.3f}")
            return finish(list(stomp_path), True, "stomp_inflation")

        # --- near-singular gate ---------------------------------------------
        if seed_min_inv >= c.STOMP_NEAR_SINGULAR_KAPPA:
            stats["skip_reason"] = "not_near_singular"
            if verbose:
                self.stamp.print(
                    f"[recover_transport] not near-singular "
                    f"(min inv_cond {seed_min_inv:.4f} >= {c.STOMP_NEAR_SINGULAR_KAPPA}); keeping seed")
            return finish(seed, False, "none")
        stats["gate_tripped"] = True
        # A low inv_condition with NO actual sigma_min collapse (>= SIGMA_TARGET)
        # is an endpoint-limited / chronically-mediocre segment, not a real
        # singularity: the re-plan has no obstacle to route around and the STOMP
        # hinge has nothing to push against. Regression sweeps showed these
        # (plumbers_block cid 5/7/10) burn ~47 s of STOMP for zero gain, so log
        # the flag and keep the seed.
        if seed_min_sig >= c.STOMP_SIGMA_TARGET:
            stats["skip_reason"] = "no_sigma_collapse"
            if verbose:
                self.stamp.print(
                    f"[recover_transport] flagged (min inv_cond {seed_min_inv:.4f}) but no "
                    f"sigma_min collapse (min sigma_min {seed_min_sig:.4f} >= "
                    f"{c.STOMP_SIGMA_TARGET}); keeping seed")
            return finish(seed, False, "none")
        if verbose:
            self.stamp.print(
                f"[recover_transport] near-singular: min inv_cond {seed_min_inv:.4f}, "
                f"min sigma_min {seed_min_sig:.4f}")

        replan_rng_base = int(rng.integers(0, STOMP_REPLAN_RNG_SPAN))
        working = seed
        working_min_sig = seed_min_sig

        # --- stage 1: singularity-aware RRT-Connect re-plan ----------------
        if seed_min_sig < c.STOMP_SIGMA_HARD_MIN:
            def collision_fn_sing(q):
                if collision_fn_validate(q):
                    return True
                return metric.sigma_min(q) < c.STOMP_SIGMA_HARD_MIN

            best, best_sig = seed, seed_min_sig
            for attempt in range(c.STOMP_REPLAN_SEEDS):
                if time.time() >= deadline:
                    break
                stats["replan_attempts"] = attempt + 1
                remaining = deadline - time.time()
                seed_i = 7_000_000 + replan_rng_base + attempt
                p = None
                with _global_rng_frozen(seed_i):
                    p = rrt_connect(
                        q_start_active, q_goal_active, distance_fn, sample_fn,
                        extend_fn, collision_fn_sing, max_iterations=1000,
                        max_time=max(min(0.45 * remaining, 20.0), 1.0),
                    )
                    if p is not None:
                        p = smooth_path(
                            p, extend_fn, collision_fn_sing, distance_fn,
                            sample_fn=sample_fn, max_iterations=1000,
                            max_time=max(min(0.2 * (deadline - time.time()), 10.0), 0.5),
                            tolerance=1e-5,
                        )
                if p is None:
                    if verbose:
                        self.stamp.print(f"[recover_transport] re-plan attempt {attempt} found no path")
                    continue
                p = np.asarray(p, dtype=float)
                if not np.allclose(p[0], q_start_active):
                    p = np.vstack([np.asarray(q_start_active, dtype=float), p])
                if not np.allclose(p[-1], q_goal_active):
                    p = np.vstack([p, np.asarray(q_goal_active, dtype=float)])
                dense_p = densify(p)
                if any(collision_fn_validate(q) for q in dense_p):
                    if verbose:
                        self.stamp.print(f"[recover_transport] re-plan attempt {attempt} fails plain collision check")
                    continue
                p_sig = float(metric.sigma_min_path(dense_p).min())
                if p_sig > best_sig * c.STOMP_REPLAN_MIN_GAIN:
                    best, best_sig = p, p_sig
                    if verbose:
                        self.stamp.print(f"[recover_transport] re-plan attempt {attempt}: min sigma_min {p_sig:.4f}")
                    if p_sig >= c.STOMP_SIGMA_HARD_MIN:
                        break
            working, working_min_sig = best, best_sig

        # --- stage 2: STOMP polish ---------------------------------------
        stomp_path = None
        stomp_info = None
        if time.time() < deadline:
            theta0 = resample_path(np.asarray(working, dtype=float), c.STOMP_N_TIMESTEPS)
            theta0[0] = np.asarray(q_start_active, dtype=float)
            theta0[-1] = np.asarray(q_goal_active, dtype=float)
            limits = np.asarray(self.arm_chain.get_active_link_bounds(), dtype=float)
            cost_state_fn = self._make_stomp_cost_state_fn(collision_fn, distance_fn)
            stomp_path, stomp_info = stomp_optimize(
                theta0, cost_state_fn, c.STOMP_NOISE_STDDEV, rng,
                n_rollouts=c.STOMP_N_ROLLOUTS, n_iterations=c.STOMP_N_ITERATIONS,
                lambda_=c.STOMP_LAMBDA,
                max_seconds=max(deadline - time.time(), 0.0),
                joint_limits=limits, convergence_tol=c.STOMP_CONVERGENCE_TOL,
                verbose=verbose,
            )
            stomp_path = np.asarray(stomp_path, dtype=float)
            stomp_path[0] = np.asarray(q_start_active, dtype=float)
            stomp_path[-1] = np.asarray(q_goal_active, dtype=float)
        stats["stomp"] = stomp_info

        # --- stage 3: acceptance --------------------------------------------
        # Candidates ranked by the min sigma_min they achieve; a candidate is
        # kept only if it beats the seed, stays within the length tolerance, and
        # (re-plan) clears the min-gain bar. STOMP output wins ties.
        candidates = []
        if stomp_path is not None:
            candidates.append(("stomp", stomp_path))
        if working is not seed:
            candidates.append(("replan", np.asarray(working, dtype=float)))

        best_stage, best_path, best_sig = "none", seed, seed_min_sig
        len_cap = seed_len_ws * (1.0 + c.STOMP_LEN_TOL)
        for stage, cand in candidates:
            dense_c = densify(cand)
            if any(collision_fn_validate(q) for q in dense_c):
                if verbose:
                    self.stamp.print(f"[recover_transport] {stage} candidate rejected: plain collision")
                continue
            cand_sig = float(metric.sigma_min_path(dense_c).min())
            cand_len = _workspace_path_length(distance_fn, cand)
            if cand_sig <= seed_min_sig:
                continue
            if cand_len > len_cap:
                if verbose:
                    self.stamp.print(f"[recover_transport] {stage} candidate rejected: length {cand_len:.1f} > {len_cap:.1f}")
                continue
            if stage == "replan" and cand_sig < seed_min_sig * c.STOMP_REPLAN_MIN_GAIN:
                continue
            if cand_sig > best_sig:
                best_stage, best_path, best_sig = stage, cand, cand_sig

        if best_stage == "none":
            if verbose:
                self.stamp.print("[recover_transport] no accepted improvement; keeping seed")
            return finish(seed, False, "none")
        if verbose:
            self.stamp.print(
                f"[recover_transport] accepted {best_stage}: "
                f"min sigma_min {seed_min_sig:.4f} -> {best_sig:.4f}")
        return finish(list(best_path), True, best_stage)

    def plan_path_with_grasp(self, q_start, q_goal, move_pickup_mesh, gripper_pickup_transform, still_meshes, open_ratio, arm_chain_other=None, arm_q_other=None, open_ratio_other=None, has_ft_sensor_other=False, retract_start=None, retract_goal=None, retract_delta=0.5, retract_clearance=1.0, max_speed=None, verbose=False, support_mesh_indices=None, gripper_target_mesh_indices=None, optimize_singularity=False, optimize_rng=None, transport_metric=False, repair_transport=False):
        '''
        Plan arm reaching with moving part in held and a single gripper open ratio
        ----------------------------------
        q_start: start q of arm (full)
        q_goal: goal q of arm (full)
        move_pickup_mesh: mesh to move at pickup pose
        still_meshes: list of still meshes
        open_ratio: open ratio of gripper
        transport_metric: this segment is a transport segment - record repair
            instrumentation on self._last_repair_stats and (Phase 1) use the
            joint-space-blended distance metric when TRANSPORT_JS_DISTANCE_BETA>0.
        repair_transport: enable Phase 3 inflation replan / Phase 4 STOMP
            inflation mode for this transport segment.
        '''
        self._last_recovery_stats = None  # populated only by the transport recovery below
        self._last_repair_stats = None    # populated only for transport segments (Phase 0)
        # Counts in the final returned path, before conversion active -> full.  The online
        # fixture patcher needs these semantic boundaries; callers still receive the same
        # path list and the motion.pkl schema remains unchanged.
        self._last_path_sections = None
        distance_fn, sample_fn, extend_fn, collision_fn = self.get_fns(move_pickup_mesh, gripper_pickup_transform, still_meshes, open_ratio, arm_chain_other=arm_chain_other, arm_q_other=arm_q_other, open_ratio_other=open_ratio_other, has_ft_sensor_other=has_ft_sensor_other, verbose=False, support_mesh_indices=support_mesh_indices, gripper_target_mesh_indices=gripper_target_mesh_indices, transport_js_blend=transport_metric)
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
                    collision_report_fn=lambda q: report_support_collision(q, 'start retract'),
                    extra_clearance=retract_clearance)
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
                        collision_report_fn=None,
                        extra_clearance=retract_clearance)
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

        # --- Phase 0: transport trajectory repair instrumentation ----------
        # Always-on for transport segments; no behaviour change, no RNG draw -
        # only self._last_repair_stats / stats.json grow. d_direct / seed_len_js
        # are on the retract-adjusted endpoints and the finalized seed waypoint
        # path, matching recover_transport_path's own seed_len_js.
        repair_stats = None
        d_direct = None
        seed_len_js_repair = None
        if transport_metric or repair_transport:
            d_direct = float(np.linalg.norm(
                np.asarray(q_goal_active, dtype=float) - np.asarray(q_start_active, dtype=float)))
            seed_len_js_repair = _joint_path_length(path)
            inflation = seed_len_js_repair / max(d_direct, _TRANSPORT_D_DIRECT_EPS)
            repair_stats = {
                'd_direct': d_direct,
                'seed_len_js': seed_len_js_repair,
                'inflation': inflation,
                'js_blend_beta': float(_cfg.TRANSPORT_JS_DISTANCE_BETA) if transport_metric else 0.0,
                'replan_attempted': False,
                'replan_accepted': False,
                'replan_len_js': None,
            }
            self._last_repair_stats = repair_stats

        # --- Phase 3: inflation replan (safety net) ------------------------
        # After smoothing, before singularity recovery: if the seed joint path is
        # far longer than the endpoints justify, try a direct path + a few
        # independent RRT seeds and keep the shortest JOINT-space candidate
        # (ranked on the densified path, not the workspace metric that misled the
        # smoother). Every random draw is on the private per-segment optimize_rng,
        # consumed through _global_rng_frozen so non-triggered segments draw zero
        # randomness and stay byte-identical.
        if (repair_transport and repair_stats is not None
                and repair_stats['inflation'] > _cfg.TRANSPORT_INFLATION_TOL
                and d_direct > _cfg.TRANSPORT_INFLATION_MIN_RAD):
            repair_stats['replan_attempted'] = True
            rrng = optimize_rng if optimize_rng is not None else np.random.default_rng(0)
            replan_base = int(rrng.integers(0, STOMP_REPLAN_RNG_SPAN))
            speed = max_speed or MAX_LIN_SPEED

            def _dense_js_len(cand):
                dense = interpolate_arm_path(self.arm_type, np.asarray(cand, dtype=float),
                                             distance_fn, max_lin_speed=speed)
                return _joint_path_length(dense), dense

            candidates = [('seed', [np.asarray(q, dtype=float) for q in path])]
            dp = direct_path(q_start_active, q_goal_active, extend_fn, collision_fn_new)
            if dp is not None:
                candidates.append(('direct', [np.asarray(q, dtype=float) for q in dp]))
            for k in range(int(_cfg.TRANSPORT_REPLAN_SEEDS)):
                p = None
                with _global_rng_frozen(4_000_000 + replan_base + k):
                    p = rrt_connect(q_start_active, q_goal_active, distance_fn, sample_fn,
                                    extend_fn, collision_fn_new, max_iterations=1000,
                                    max_time=5.0)
                    if p is not None:
                        p = smooth_path(p, extend_fn, collision_fn_new, distance_fn,
                                        sample_fn=sample_fn, max_iterations=1000,
                                        max_time=5.0, tolerance=1e-5)
                if p is None:
                    continue
                p = [np.asarray(q, dtype=float) for q in p]
                if not np.allclose(p[0], q_start_active):
                    p = [np.asarray(q_start_active, dtype=float)] + p
                if not np.allclose(p[-1], q_goal_active):
                    p = p + [np.asarray(q_goal_active, dtype=float)]
                _, dense_p = _dense_js_len(p)
                if any(collision_fn_new(q) for q in dense_p):
                    continue
                candidates.append(('replan', p))

            seed_js, _ = _dense_js_len(path)
            best_tag, best_js, best_cand = 'seed', seed_js, path
            for tag, cand in candidates:
                cand_js, _ = _dense_js_len(cand)
                if cand_js < best_js:
                    best_tag, best_js, best_cand = tag, cand_js, cand
            repair_stats['replan_len_js'] = best_js
            if best_tag != 'seed' and best_js < seed_js * (1.0 - _cfg.TRANSPORT_REPLAN_MIN_GAIN):
                path = [np.asarray(q, dtype=float) for q in best_cand]
                using_smoothed_path = False
                repair_stats['replan_accepted'] = True
                if verbose:
                    self.stamp.print(
                        f'[plan_path_with_grasp] inflation replan accepted ({best_tag}): '
                        f'joint length {seed_js:.3f} -> {best_js:.3f}')

        # Transport singularity recovery (opt-in): between the fixed, retract-
        # adjusted endpoints only. Returns the seed verbatim unless it can find
        # a collision-free path with a strictly higher min sigma_min within the
        # length tolerance. Never touches switch/assembly (those never pass the
        # kwarg) nor the retract jogs concatenated below. Phase 4: also entered in
        # "inflation mode" for a residually-inflated, non-singular transport seed.
        recovery_changed = False
        inflation_mode = False
        if repair_transport and repair_stats is not None and d_direct is not None:
            cur_len_js = _joint_path_length(path)
            cur_inflation = cur_len_js / max(d_direct, _TRANSPORT_D_DIRECT_EPS)
            inflation_mode = (
                cur_inflation > _cfg.STOMP_INFLATION_TOL
                and d_direct > _cfg.TRANSPORT_INFLATION_MIN_RAD
            )
        if ((optimize_singularity or inflation_mode)
                and getattr(self, '_metric', None) is not None):
            rec_rng = optimize_rng if optimize_rng is not None else np.random.default_rng(0)
            rec_path, recovery_changed, rec_stats = self.recover_transport_path(
                path, q_start_active, q_goal_active, distance_fn, sample_fn, extend_fn,
                collision_fn, collision_fn_new, rng=rec_rng,
                deadline=time.time() + _cfg.STOMP_SEGMENT_MAX_SECONDS,
                max_speed=max_speed, verbose=verbose,
                inflation_mode=inflation_mode and not optimize_singularity,
                d_direct=d_direct)
            self._last_recovery_stats = rec_stats
            if recovery_changed:
                path = [np.asarray(q, dtype=float) for q in rec_path]
                using_smoothed_path = False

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
        if colliding_path_index is not None and using_smoothed_path and not recovery_changed:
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

        self._last_path_sections = {
            'start_retract_count': len(path_start_retract),
            'core_count': len(path),
            'goal_retract_count': len(path_goal_retract),
        }
        path = path_start_retract + path + path_goal_retract[::-1]
        path = [self.arm_chain.active_to_full(q) for q in path]
        return path

    def plan_path(self, q_start, q_goal, part_meshes, open_ratio, arm_chain_other=None, arm_q_other=None, open_ratio_other=None, has_ft_sensor_other=False, retract_start=None, retract_goal=None, retract_delta=0.5, retract_clearance=1.0, max_speed=None, verbose=False, gripper_target_mesh_indices=None, optimize_singularity=False, optimize_rng=None, transport_metric=False, repair_transport=False):
        '''
        Plan arm reaching/retracting with no part in held
        '''
        return self.plan_path_with_grasp(q_start, q_goal, move_pickup_mesh=None, gripper_pickup_transform=None, still_meshes=part_meshes, open_ratio=open_ratio,
                                         arm_chain_other=arm_chain_other, arm_q_other=arm_q_other, open_ratio_other=open_ratio_other, has_ft_sensor_other=has_ft_sensor_other,
                                         retract_start=retract_start, retract_goal=retract_goal, retract_delta=retract_delta, retract_clearance=retract_clearance, max_speed=max_speed, verbose=verbose,
                                         gripper_target_mesh_indices=gripper_target_mesh_indices, optimize_singularity=optimize_singularity, optimize_rng=optimize_rng,
                                         transport_metric=transport_metric, repair_transport=repair_transport)
    
    def plan_path_switch(self, q_start, q_goal, part_meshes, open_ratio, open_ratio_next, arm_chain_other=None, arm_q_other=None, open_ratio_other=None, has_ft_sensor_other=False, retract_start=None, retract_goal=None, retract_delta=0.5, retract_clearance=1.0, max_speed=None, verbose=False, resolve_goal_ik=False, return_goal=False, gripper_target_mesh_indices=None):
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
                # The naive goal IK landed in collision. Re-solve the goal POSE
                # and keep the collision-free branch CLOSEST to q_start, not the
                # first random hit: a far branch here forces the arm through a
                # large, avoidable reconfiguration (the same failure mode the
                # Phase-2 transport branch reconciliation fixes, ranked the same
                # way - nearest same-pose collision-free config to the start).
                goal_pose = self.arm_chain.forward_kinematics(q_goal)
                tgt_pos, tgt_rot = goal_pose[:3, 3], goal_pose[:3, :3]
                q_start_active = np.asarray(
                    self.arm_chain.active_from_full(q_start), dtype=float)
                bounds = np.asarray(
                    self.arm_chain.get_active_link_bounds(), dtype=float)
                lower, upper = bounds[:, 0], bounds[:, 1]

                q_start_full = np.asarray(q_start, dtype=float)
                n_j = len(q_start_active)
                seeds = [q_start_full]
                for reg in (0.3, 1.0, 3.0):
                    q = self.inverse_kinematics(
                        tgt_pos, tgt_rot, q_init=q_start_full,
                        n_restart=1, optimizer='least_squares',
                        regularization_parameter=reg)
                    if q is not None:
                        seeds.append(np.asarray(q, dtype=float))
                # structured +/-pi branch flips around q_start (single joint and
                # elbow/wrist pairs) - same seed families as reconcile_ik.
                for j in range(n_j):
                    for sgn in (np.pi, -np.pi):
                        cand = q_start_active.copy()
                        cand[j] += sgn
                        if lower[j] <= cand[j] <= upper[j]:
                            seeds.append(self.arm_chain.active_to_full(cand))
                for a_j, b_j in ((1, 3), (2, 4), (3, 5), (4, 6), (2, 6)):
                    if a_j >= n_j or b_j >= n_j:
                        continue
                    for sa in (np.pi, -np.pi):
                        for sb in (np.pi, -np.pi):
                            cand = q_start_active.copy()
                            cand[a_j] += sa
                            cand[b_j] += sb
                            if (lower[a_j] <= cand[a_j] <= upper[a_j]
                                    and lower[b_j] <= cand[b_j] <= upper[b_j]):
                                seeds.append(self.arm_chain.active_to_full(cand))
                for _ in range(60):
                    seeds.append(self.arm_chain.sample_joint_angles())

                resolved_goal, resolved_d = None, np.inf
                for q_seed in seeds:
                    q_candidate = self.inverse_kinematics(
                        tgt_pos, tgt_rot, q_init=np.asarray(q_seed, dtype=float),
                        n_restart=1, optimizer='least_squares',
                        regularization_parameter=1.0)
                    if q_candidate is None:
                        continue
                    q_candidate_active = np.asarray(
                        self.arm_chain.active_from_full(q_candidate), dtype=float)
                    if np.any(q_candidate_active < lower - 1e-9) or np.any(
                            q_candidate_active > upper + 1e-9):
                        continue
                    fk = self.arm_chain.forward_kinematics(
                        self.arm_chain.active_to_full(q_candidate_active))
                    if np.linalg.norm(fk[:3, 3] - tgt_pos) > 1e-3:       # < 1e-3 cm
                        continue
                    if 1.0 - np.trace(fk[:3, :3].T @ tgt_rot) / 3.0 > 1e-4:
                        continue
                    if goal_collision_fn(
                        q_candidate_active, buffered=False,
                        move_ground_buffer=False,
                        allow_gripper_target_contact=allow_target_contact,
                    ):
                        continue
                    d = float(np.linalg.norm(q_candidate_active - q_start_active))
                    if d < resolved_d:
                        resolved_goal, resolved_d = q_candidate, d

                if resolved_goal is None:
                    if verbose: self.stamp.print('[plan_path_switch] no collision-free IK branch for goal pose')
                    if return_goal:
                        return None, None, q_goal
                    return None, None
                q_goal = resolved_goal
                if verbose: self.stamp.print(
                    f'[plan_path_switch] selected closest collision-free IK branch '
                    f'for goal pose (|q - q_start| = {resolved_d:.3f} rad)')
        path = self.plan_path(q_start, q_goal, part_meshes, open_ratio=open_ratio_transport,
                                         arm_chain_other=arm_chain_other, arm_q_other=arm_q_other, open_ratio_other=open_ratio_other, has_ft_sensor_other=has_ft_sensor_other,
                                         retract_start=retract_start, retract_goal=retract_goal, retract_delta=retract_delta, retract_clearance=retract_clearance, max_speed=max_speed, verbose=verbose,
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
