import os
import sys
import numpy as np
import argparse
import json
import pickle
import trimesh

"""
COORDINATE FRAME HIERARCHY & TRANSFORM CONVENTIONS
====================================================

Key Frames (all use wxyz quaternion convention):
  - robot-base: Robot's base coordinate frame (origin at robot mounting point)
  - vision: Vision system's measurement frame (e.g., centroid or custom origin)
  - CAD: CAD mesh coordinate frame (true collision/grasp origin)
  - planning: Simulator world frame (from planner/grasp database, 100x scale for Panda/XArm7)
  - gripper: End-effector tool frame

Frame Transformations (named as T_from_to):
  1. T_base_vision_part: Part pose from vision system → robot-base frame (INPUT from vision)
  
  2. T_vision_to_cad: Calibration offset (vision origin → CAD mesh origin)
     - Centroid mode: Computed from mesh centroid offset
     - Custom mode: User-provided manual calibration
  
  3. T_base_cad_part = T_base_vision_part @ T_vision_to_cad
     - Final part pose in robot-base frame (used for collision & visualization)
  
  4. T_plan_part: Part pose in simulator frame (loaded from planning database)
     - Used only to extract relative grasp poses from planner
  
  5. T_cad_part_gripper: Gripper pose relative to part (part-frame)
     - Extracted from planner: T_cad_part_gripper = inv(T_plan_part) @ T_plan_gripper
     - Does NOT depend on vision or real-world part pose
  
  6. T_base_gripper_target = T_base_vision_part @ T_vision_to_cad @ T_cad_part_gripper
     - Final gripper target in robot-base frame
     - Fed to IK solver to compute joint angles (q_target)

Transform Convention: T_frame1_frame2 @ point_in_frame2 = point_in_frame1
(Follow robot kinematics standard: right-multiply points)
"""

project_base_dir = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
if project_base_dir not in sys.path:
    sys.path.append(project_base_dir)

from assets.transform import mat_to_pos_quat, get_transform_matrix_quat
from assets.load import load_pos_quat_dict
from planning.robot.util_arm import get_arm_chain, get_ik_target_orientation
from planning.robot.geometry import (
    load_gripper_meshes,
    transform_gripper_meshes,
    load_arm_meshes,
    get_arm_meshes_transforms,
)
from planning.robot.workcell import get_assembly_center


def build_transform(position: np.ndarray, quat_wxyz: np.ndarray) -> np.ndarray:
    """
    Build a 4x4 homogenous transform matrix from position and wxyz quaternion.
    
    Transform convention: T @ point -> transformed_point
    - Returns a 4x4 SE(3) matrix suitable for composition via matrix multiplication
    """
    position = np.asarray(position, dtype=float).reshape(3)
    quat_wxyz = np.asarray(quat_wxyz, dtype=float).reshape(4)
    w, x, y, z = quat_wxyz

    R = np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])

    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = position
    return T


def centroid_origin_offset(cad_centroid: np.ndarray, vision_centroid: np.ndarray = None) -> np.ndarray:
    """
    Build T_vision_to_cad: calibration transform from vision frame to CAD asset frame.
    
    Used when vision system reports part pose with origin at centroid rather than CAD origin.
    Maps a point from CAD frame into vision frame: p_vision = p_cad - cad_centroid.
    
    Frame composition: T_base_cad_part = T_base_vision_part @ T_vision_to_cad
    This adjusts the vision pose to align with actual CAD/collision mesh origins.

    Args:
        cad_centroid: CAD mesh centroid (in CAD part-frame coordinates).
        vision_centroid: Vision system's detected centroid (in vision part-frame).
            If omitted, assumed [0, 0, 0].
    """
    cad_centroid = np.asarray(cad_centroid, dtype=float).reshape(3)
    if vision_centroid is None:
        vision_centroid = np.zeros(3)
    else:
        vision_centroid = np.asarray(vision_centroid, dtype=float).reshape(3)

    # T_vision_to_cad maps CAD-frame points into vision-frame coordinates.
    # If vision origin is centroid and axes are aligned:
    # p_vision = p_cad - cad_centroid (+ vision_centroid if non-zero)
    T = np.eye(4)
    T[:3, 3] = vision_centroid - cad_centroid
    return T


def compose_gripper_target(
    T_base_vision_part: np.ndarray,
    T_vision_to_cad: np.ndarray,
    T_cad_part_gripper: np.ndarray,
) -> np.ndarray:
    """
    Compose the final gripper target pose in robot-base frame via transform chain.
    
    Frame chain composition (right-to-left application):
      T_base_gripper_target = T_base_vision_part @ T_vision_to_cad @ T_cad_part_gripper
    
    Where:
      - T_base_vision_part: Part pose from vision system (in robot base frame)
      - T_vision_to_cad: Calibration offset (vision origin → CAD mesh origin)
      - T_cad_part_gripper: Grasp-relative gripper pose (from planner, CAD frame)
    
    Result: Gripper target in robot-base frame, ready for IK solving.
    """
    T_base_cad_part = T_base_vision_part @ T_vision_to_cad
    T_base_gripper_target = T_base_cad_part @ T_cad_part_gripper
    return T_base_gripper_target


def resolve_component_key(grasps_dict: dict, component_id: str) -> str:
    candidates = [str(component_id)]
    if str(component_id).startswith('part'):
        candidates.append(str(component_id).replace('part', '', 1))
    else:
        candidates.append(f'part{component_id}')

    for key in candidates:
        if key in grasps_dict:
            return key

    raise KeyError(f'Component {component_id} not found in grasps. Available: {list(grasps_dict.keys())}')


def get_part_transform_in_planning(assembly_dir: str, arm_type: str, component_key: str) -> np.ndarray:
    pos_dict, quat_dict = load_pos_quat_dict(assembly_dir, transform='final')
    if component_key not in pos_dict:
        raise KeyError(f'Component {component_key} not found in assembly {assembly_dir}')

    pos = np.asarray(pos_dict[component_key], dtype=float) + get_assembly_center(arm_type)
    quat = np.asarray(quat_dict[component_key], dtype=float)
    return get_transform_matrix_quat(pos, quat)


def get_cad_part_to_gripper_from_grasp(grasp_obj, T_plan_part: np.ndarray) -> np.ndarray:
    """
    Extract grasp-relative gripper pose (CAD frame) from simulator grasp.
    
    Input grasp_obj is in planning-world frame.
    We need to convert to part-relative frame for real-world integration.
    
    Frames:
      - T_plan_gripper: Gripper pose in simulator world (from grasp database)
      - T_plan_part: Part pose in simulator world
      - T_cad_part_gripper: Gripper relative to part (what we need for real robot)
    
    Extraction: T_cad_part_gripper = T_plan_part^-1 @ T_plan_gripper
    """
    T_plan_gripper = get_transform_matrix_quat(grasp_obj.pos, grasp_obj.quat)
    return np.linalg.inv(T_plan_part) @ T_plan_gripper


def make_scene_manager(scene_meshes, use_ground_plane=True):
    manager = trimesh.collision.CollisionManager()

    if use_ground_plane:
        ground_mesh = trimesh.creation.box((1000, 1000, 0.4))
        manager.add_object('ground', ground_mesh)

    for i, mesh in enumerate(scene_meshes):
        manager.add_object(f'scene_{i}', mesh)

    return manager


def transform_arm_meshes_to_world(arm_meshes, arm_chain, q_full):
    transforms = get_arm_meshes_transforms(arm_meshes, arm_chain, q_full)
    out = {}
    for name, mesh in arm_meshes.items():
        mesh_world = mesh.copy()
        mesh_world.apply_transform(transforms[name])
        out[name] = mesh_world
    return out


def get_arm_base_link_name(arm_type: str) -> str:
    if arm_type == 'panda':
        return 'panda_link0'
    if arm_type == 'xarm7':
        return 'linkbase'
    if arm_type == 'ur5e':
        return 'base_link'
    return ''


def check_collision_with_scene(meshes: dict, scene_manager, ignore_pairs=None) -> tuple[bool, str]:
    if ignore_pairs is None:
        ignore_pairs = set()

    mesh_manager = trimesh.collision.CollisionManager()
    for name, mesh in meshes.items():
        mesh_manager.add_object(name, mesh)

    in_collision, names = mesh_manager.in_collision_other(scene_manager, return_names=True)
    if not in_collision:
        return False, ''

    for name_a, name_b in names:
        pair = (name_a, name_b)
        pair_rev = (name_b, name_a)
        if pair in ignore_pairs or pair_rev in ignore_pairs:
            continue
        return True, f'{name_a}<->{name_b}'

    return False, ''


def parse_xyz(value: str) -> np.ndarray:
    vals = [float(v.strip()) for v in value.split(',')]
    if len(vals) != 3:
        raise ValueError(f'Expected 3 comma-separated values, got: {value}')
    return np.array(vals, dtype=float)


def parse_wxyz(value: str) -> np.ndarray:
    vals = [float(v.strip()) for v in value.split(',')]
    if len(vals) != 4:
        raise ValueError(f'Expected 4 comma-separated values, got: {value}')
    return np.array(vals, dtype=float)


def serialize_result(result: dict, T_base_cad_part: np.ndarray) -> dict:
    return {
        'component_key': result['component_key'],
        'grasp_id': result['grasp_id'],
        'arm_type': result['arm_type'],
        'gripper_type': result['gripper_type'],
        'open_ratio': result['open_ratio'],
        'target_pos': result['target_pos'].tolist(),
        'target_quat_wxyz': result['target_quat_wxyz'].tolist(),
        'q_target': result['q_target'].tolist(),
        'T_cad_part_gripper': result['T_cad_part_gripper'].tolist(),
        'T_base_gripper_target': result['T_base_gripper_target'].tolist(),
        'T_base_cad_part': T_base_cad_part.tolist(),
    }


def load_scene_meshes(mesh_paths):
    meshes = []
    for path in mesh_paths:
        mesh = trimesh.load_mesh(path, process=False, maintain_order=True)
        if isinstance(mesh, trimesh.Scene):
            for g in mesh.geometry.values():
                meshes.append(g)
        else:
            meshes.append(mesh)
    return meshes


def compute_grasp_from_detection(
    grasps_path: str,
    assembly_dir: str,
    component_id: str,
    vision_part_pos,
    vision_part_quat_wxyz=None,
    vision_origin: str = 'custom',
    vision_centroid=None,
    vision_to_cad_pos=None,
    vision_to_cad_quat_wxyz=None,
    scene_meshes=None,
    use_ground_plane: bool = True,
    q_current=None,
):
    """
    Integration-friendly API for ROS2/other runtime pipelines.
    
    Main entry point for grasp selection and IK solving.
    
    Transforms involved:
      - T_base_vision_part: Part pose from vision system (input)
      - T_vision_to_cad: Calibration offset (computed from vision_origin mode)
      - T_base_cad_part: Final part pose in robot base frame (derived)
    """
    if vision_part_quat_wxyz is None:
        vision_part_quat_wxyz = [1.0, 0.0, 0.0, 0.0]
    if vision_to_cad_pos is None:
        vision_to_cad_pos = [0.0, 0.0, 0.0]
    if vision_to_cad_quat_wxyz is None:
        vision_to_cad_quat_wxyz = [1.0, 0.0, 0.0, 0.0]
    if vision_centroid is None:
        vision_centroid = [0.0, 0.0, 0.0]
    if scene_meshes is None:
        scene_meshes = []

    # T_base_vision_part: Part pose as detected/reported by vision system, in robot-base frame
    T_base_vision_part = build_transform(np.asarray(vision_part_pos, dtype=float), np.asarray(vision_part_quat_wxyz, dtype=float))

    # T_vision_to_cad: Calibration offset from vision measurement origin to true CAD mesh origin
    if vision_origin == 'centroid':
        mesh_path = os.path.join(assembly_dir, f'{component_id}.obj')
        if not os.path.exists(mesh_path):
            mesh_path = os.path.join(assembly_dir, f'{str(component_id).replace("part", "")}.obj')
        if not os.path.exists(mesh_path):
            raise FileNotFoundError(f'Could not locate part mesh for centroid mode in {assembly_dir}')
        mesh = trimesh.load_mesh(mesh_path, process=False, maintain_order=True)
        cad_centroid = np.asarray(mesh.centroid)
        # Centroid mode: vision reports part position at centroid; compute offset to CAD origin
        T_vision_to_cad = centroid_origin_offset(cad_centroid, np.asarray(vision_centroid, dtype=float))
    else:
        # Custom mode: use explicit calibration offset provided by user
        T_vision_to_cad = build_transform(np.asarray(vision_to_cad_pos, dtype=float), np.asarray(vision_to_cad_quat_wxyz, dtype=float))

    result = select_feasible_grasp_from_pickle(
        grasps_path=grasps_path,
        assembly_dir=assembly_dir,
        component_id=str(component_id),
        T_base_vision_part=T_base_vision_part,
        T_vision_to_cad=T_vision_to_cad,
        scene_meshes=scene_meshes,
        use_ground_plane=use_ground_plane,
        q_current=None if q_current is None else np.asarray(q_current, dtype=float),
    )

    # Compose final part transform in robot-base frame
    # This is useful for tracking and visualization
    T_base_cad_part = T_base_vision_part @ T_vision_to_cad
    return result, T_base_cad_part


def load_component_mesh(assembly_dir: str, component_key: str):
    mesh_path = os.path.join(assembly_dir, f'{component_key}.obj')
    if not os.path.exists(mesh_path) and str(component_key).startswith('part'):
        mesh_path = os.path.join(assembly_dir, f'{str(component_key).replace("part", "", 1)}.obj')
    if not os.path.exists(mesh_path):
        raise FileNotFoundError(f'Component mesh not found for {component_key} in {assembly_dir}')
    return trimesh.load_mesh(mesh_path, process=False, maintain_order=True)


def visualize_selected_grasp(
    result: dict,
    assembly_dir: str,
    T_base_cad_part: np.ndarray,
    scene_meshes,
    use_ground_plane: bool,
):
    """
    Visualize the selected grasp with part, arm, gripper, and scene geometry.
    
    Uses the following transforms:
      - T_base_cad_part: Part pose in robot-base frame (for positioning part mesh)
      - T_base_gripper_target: From result dict; final gripper target (for positioning gripper mesh)
      - q_target: From result dict; joint angles (for positioning arm links)
    """
    asset_folder = os.path.join(project_base_dir, 'assets')
    arm_type = result['arm_type']
    gripper_type = result['gripper_type']

    # Part mesh: load CAD and transform to robot-base frame using T_base_cad_part
    part_mesh = load_component_mesh(assembly_dir, result['component_key'])
    part_mesh_world = part_mesh.copy()
    part_mesh_world.apply_transform(T_base_cad_part)  # CAD frame → robot-base frame
    part_mesh_world.visual.face_colors = [240, 210, 90, 255]

    # Gripper mesh: load gripper model and transform to final target pose in robot-base frame
    # T_base_gripper_target contains target_pos + target_quat_wxyz from result
    gripper_meshes = load_gripper_meshes(gripper_type, asset_folder)
    gripper_world = transform_gripper_meshes(
        gripper_type,
        gripper_meshes,
        np.asarray(result['target_pos']),        # Gripper target position in base frame
        np.asarray(result['target_quat_wxyz']),  # Gripper target orientation in base frame
        np.eye(4),                               # No additional transformation
        result['open_ratio'],                    # Gripper finger opening ratio
    )
    gripper_world_list = []
    for mesh in gripper_world.values():
        mesh_i = mesh.copy()
        mesh_i.visual.face_colors = [200, 100, 100, 255]
        gripper_world_list.append(mesh_i)

    # Arm mesh: load robot arm model and transform to current joint configuration (q_target)
    # q_target: joint angles computed by IK solver for gripper target pose
    arm_meshes = load_arm_meshes(arm_type, asset_folder)
    arm_chain = get_arm_chain(arm_type, motion_type='move')
    arm_world = transform_arm_meshes_to_world(arm_meshes, arm_chain, np.asarray(result['q_target']))
    arm_world_list = []
    for mesh in arm_world.values():
        mesh_i = mesh.copy()
        mesh_i.visual.face_colors = [100, 150, 200, 255]
        arm_world_list.append(mesh_i)

    # Target gripper frame visualization: render axes at the final gripper target pose
    # T_base_gripper_target: 4x4 transform defining where the gripper should be in robot-base frame
    axis = trimesh.creation.axis(origin_size=0.02, axis_length=0.12)
    axis.apply_transform(np.asarray(result['T_base_gripper_target']))

    viz_meshes = [part_mesh_world, *arm_world_list, *gripper_world_list, axis]

    # Camera-fit reference excludes large background geometry
    focus_scene = trimesh.Scene(viz_meshes)
    focus_bounds = focus_scene.bounds
    focus_center = (focus_bounds[0] + focus_bounds[1]) / 2.0
    focus_extent = np.maximum(focus_bounds[1] - focus_bounds[0], 1e-6)
    focus_distance = float(np.max(focus_extent) * 2.2)

    # scene meshes
    for mesh in scene_meshes:
        mesh_i = mesh.copy()
        mesh_i.visual.face_colors = [160, 160, 160, 200]
        viz_meshes.append(mesh_i)

    # ground plane (local patch near target to keep camera scaling stable)
    if use_ground_plane:
        center_xy = np.asarray(result['target_pos'])[:2]
        ground_mesh = trimesh.creation.box((220.0, 220.0, 0.4))
        ground_T = np.eye(4)
        ground_T[:3, 3] = [center_xy[0], center_xy[1], -0.2]
        ground_mesh.apply_transform(ground_T)
        ground_mesh.visual.face_colors = [180, 180, 180, 180]
        viz_meshes.append(ground_mesh)

    scene = trimesh.Scene(viz_meshes)
    scene.set_camera(angles=(0.65, 0.0, 0.85), distance=focus_distance, center=focus_center)
    print(f'[compute_real_grasp] visualize: geometries={len(scene.geometry)}, center={focus_center.tolist()}, extent={focus_extent.tolist()}, distance={focus_distance:.3f}')
    scene.show()


def select_feasible_grasp_from_pickle(
    grasps_path: str,
    assembly_dir: str,
    component_id: str,
    T_base_vision_part: np.ndarray,
    T_vision_to_cad: np.ndarray,
    scene_meshes=None,
    use_ground_plane=True,
    q_current=None,
):
    """
    Select the best feasible grasp from grasp database.
    
    Iterates candidates, filters by:
      1. IK feasibility (joint angles exist for gripper target)
      2. Gripper collision (with scene/ground)
      3. Arm collision (with scene/ground, excluding base-ground contact)
    
    Scores by grasp ID (prefer earlier/stable grasps) or joint distance (prefer close to q_current).
    
    Key transforms used internally:
      - T_plan_part: Part pose in simulator frame (for extracting relative grasp poses)
      - T_base_vision_part: Part pose from vision (input)
      - T_vision_to_cad: Calibration offset (input)
      - T_cad_part_gripper: Grasp-relative pose extracted from planner (part → gripper)
      - T_base_gripper_target: Final target in robot-base frame (for IK and collision)
    """
    if scene_meshes is None:
        scene_meshes = []

    with open(grasps_path, 'rb') as f:
        data = pickle.load(f)

    arm_type = data['arm']
    gripper_type = data['gripper']
    grasps_dict = data['grasps']
    component_key = resolve_component_key(grasps_dict, component_id)

    grasp_candidates = grasps_dict[component_key].get('move', [])
    if len(grasp_candidates) == 0:
        raise ValueError(f'No move grasps available for component {component_key}')

    T_plan_part = get_part_transform_in_planning(assembly_dir, arm_type, component_key)

    asset_folder = os.path.join(project_base_dir, 'assets')
    gripper_meshes = load_gripper_meshes(gripper_type, asset_folder)
    arm_meshes = load_arm_meshes(arm_type, asset_folder)
    arm_chain = get_arm_chain(arm_type, motion_type='move')

    scene_manager = make_scene_manager(scene_meshes, use_ground_plane=use_ground_plane)
    arm_base_name = get_arm_base_link_name(arm_type)

    best = None
    best_score = np.inf

    for grasp_traj in grasp_candidates:
        if len(grasp_traj) == 0:
            continue
        grasp = grasp_traj[0]

        # Extract grasp-relative pose (part frame → gripper frame) from planner database
        T_cad_part_gripper = get_cad_part_to_gripper_from_grasp(grasp, T_plan_part)
        
        # Compose final gripper target in robot-base frame
        T_base_gripper_target = compose_gripper_target(T_base_vision_part, T_vision_to_cad, T_cad_part_gripper)
        target_pos, target_quat = mat_to_pos_quat(T_base_gripper_target)

        q_target = compute_joint_angles_for_grasp(
            arm_type=arm_type,
            gripper_type=gripper_type,
            T_base_vision_part=T_base_vision_part,
            T_vision_to_cad=T_vision_to_cad,
            T_cad_part_gripper=T_cad_part_gripper,
            q_current=q_current,
        )
        if q_target is None:
            continue

        gripper_world = transform_gripper_meshes(
            gripper_type,
            gripper_meshes,
            target_pos,
            target_quat,
            np.eye(4),
            grasp.open_ratio,
        )
        collision_gripper, col_name_gripper = check_collision_with_scene(gripper_world, scene_manager)
        if collision_gripper:
            continue

        arm_world = transform_arm_meshes_to_world(arm_meshes, arm_chain, q_target)
        ignore_pairs = {(arm_base_name, 'ground')} if use_ground_plane else set()
        collision_arm, col_name_arm = check_collision_with_scene(arm_world, scene_manager, ignore_pairs=ignore_pairs)
        if collision_arm:
            continue

        if q_current is None:
            score = float(grasp.grasp_id)
        else:
            q_ref = np.asarray(q_current, dtype=float)
            q_t = np.asarray(q_target, dtype=float)
            min_len = min(len(q_ref), len(q_t))
            score = float(np.linalg.norm(q_t[:min_len] - q_ref[:min_len]))

        if score < best_score:
            best_score = score
            best = {
                'component_key': component_key,
                'grasp_id': int(grasp.grasp_id),
                'arm_type': arm_type,
                'gripper_type': gripper_type,
                'open_ratio': float(grasp.open_ratio),
                'T_cad_part_gripper': T_cad_part_gripper,
                'T_base_gripper_target': T_base_gripper_target,
                'target_pos': target_pos,
                'target_quat_wxyz': target_quat,
                'q_target': q_target,
                'collision_debug': {
                    'gripper': col_name_gripper,
                    'arm': col_name_arm,
                },
            }

    if best is None:
        raise RuntimeError('No feasible grasp found after IK and scene-collision checks.')

    return best


def compute_joint_angles_for_grasp(
    arm_type: str,
    gripper_type: str,
    T_base_vision_part: np.ndarray,
    T_vision_to_cad: np.ndarray,
    T_cad_part_gripper: np.ndarray,
    q_current: np.ndarray = None
):
    """
    Computes the joint angles required for the real robot to grasp the part.
    
    Reconciles vision-based detection poses with planned grasp trajectories via transform composition.

    Args:
        arm_type (str): Robot arm type (e.g., 'panda', 'ur5e', 'xarm7').
        gripper_type (str): Gripper type (e.g., 'panda', 'robotiq-85').
        T_base_vision_part (np.ndarray): 4x4 homogenous matrix: part pose from vision system 
                                         in robot-base frame.
        T_vision_to_cad (np.ndarray): 4x4 homogenous calibration matrix: vision measurement 
                                      origin → true CAD mesh origin.
        T_cad_part_gripper (np.ndarray): 4x4 homogenous matrix: gripper pose relative to part 
                                         (from planner, CAD frame).
        q_current (np.ndarray): Optional seed joint angles for IK initialization. 
                                If None, uses arm rest pose.

    Returns:
        np.ndarray: Full joint state for robot (includes fixed joints). None if IK fails.
    """
    # 1. Compose transform chain to compute final gripper target in robot-base frame:
    #    T_base_gripper_target = T_base_vision_part @ T_vision_to_cad @ T_cad_part_gripper
    # This combines:
    #   - Vision's detected part position
    #   - Calibration offset (vision origin → CAD origin)
    #   - Planned grasp relative pose (part → gripper)
    T_base_gripper_target = compose_gripper_target(T_base_vision_part, T_vision_to_cad, T_cad_part_gripper)
    
    # Extract position and orientation for IK solver
    target_pos, target_quat_wxyz = mat_to_pos_quat(T_base_gripper_target)
    
    # 2. Setup IK solver with kinematic chain for specified arm
    arm_chain = get_arm_chain(arm_type, motion_type='move')
    
    # Initialize solver seed: use current pose or arm's rest configuration
    if q_current is None:
        # Default: use arm's natural rest/home pose (ergonomic starting config)
        q_current = arm_chain.active_to_full(arm_chain.rest_q)
    else:
        # User-provided seed: ensure it includes fixed joints (e.g., base position/orientation)
        if len(q_current) == len(arm_chain.active_links):
            q_current = arm_chain.active_to_full(q_current)
            
    # Reorient target to match arm's gripper frame convention
    # (Different grippers may have different tool-frame orientations)
    target_ori = get_ik_target_orientation(arm_chain, gripper_type, target_quat_wxyz)
    
    # 3. Solve Inverse Kinematics
    # Numerically solve for joint angles that achieve the target gripper pose in base frame.
    # Uses L-BFGS-B optimizer to minimize end-effector error from target position/orientation.
    q_target, ik_success = arm_chain.inverse_kinematics(
        target_position=target_pos,                 # Desired gripper position in base frame
        target_orientation=target_ori,              # Desired gripper orientation
        orientation_mode='all',                     # Optimize full orientation (not just axis align)
        initial_position=q_current,                 # Seed config to avoid bad local minima
        optimizer='L-BFGS-B',                       # Quasi-Newton gradient descent
        regularization_parameter=0.0                # No joint damping to prefer accuracy
    )
    
    if not ik_success:
        print("Warning: IK solver failed to find a valid solution for the target pose.")
        return None
        
    # Return full joint state (includes fixed joints like mobile base if present)
    return q_target


def main():
    parser = argparse.ArgumentParser(description='Select feasible grasp from grasps.pkl for a component and compute IK target.')
    parser.add_argument('--grasps-path', type=str, required=True, help='Path to grasps.pkl')
    parser.add_argument('--assembly-dir', type=str, required=True, help='Assembly directory (e.g., assets/fabrica/custom1)')
    parser.add_argument('--component-id', type=str, required=True, help='Component id (e.g., 0 or part0)')

    parser.add_argument('--vision-part-pos', type=str, required=True, help='Vision part position as x,y,z in robot base frame')
    parser.add_argument('--vision-part-quat', type=str, default='1,0,0,0', help='Vision part orientation as w,x,y,z')

    parser.add_argument('--vision-origin', type=str, default='custom', choices=['custom', 'centroid'], help='Vision origin type')
    parser.add_argument('--vision-centroid', type=str, default='0,0,0', help='Vision centroid in vision-part frame (x,y,z)')
    parser.add_argument('--vision-to-cad-pos', type=str, default='0,0,0', help='Custom T_vision_to_cad translation (x,y,z)')
    parser.add_argument('--vision-to-cad-quat', type=str, default='1,0,0,0', help='Custom T_vision_to_cad rotation (w,x,y,z)')

    parser.add_argument('--scene-meshes', nargs='*', default=[], help='Optional scene mesh paths in robot base frame')
    parser.add_argument('--no-ground-plane', action='store_true', help='Disable default ground-plane collision checking')

    parser.add_argument('--q-current', type=str, default=None, help='Optional current joints as comma-separated list')
    parser.add_argument('--output-json', type=str, default=None, help='Optional output json path')
    parser.add_argument('--request-json', type=str, default=None, help='Optional request json path for direct integration payload')
    parser.add_argument('--visualize', action='store_true', help='Visualize selected grasp with part, arm, gripper, and scene meshes')
    args = parser.parse_args()

    if args.request_json is not None:
        with open(args.request_json, 'r') as f:
            request = json.load(f)

        scene_paths = request.get('scene_meshes', [])
        scene_meshes = load_scene_meshes(scene_paths)

        result, T_base_cad_part = compute_grasp_from_detection(
            grasps_path=request.get('grasps_path', args.grasps_path),
            assembly_dir=request.get('assembly_dir', args.assembly_dir),
            component_id=str(request.get('component_id', args.component_id)),
            vision_part_pos=request['vision_part_pose']['position'],
            vision_part_quat_wxyz=request['vision_part_pose'].get('quat_wxyz', [1.0, 0.0, 0.0, 0.0]),
            vision_origin=request.get('vision_origin', 'custom'),
            vision_centroid=request.get('vision_centroid', [0.0, 0.0, 0.0]),
            vision_to_cad_pos=request.get('vision_to_cad', {}).get('position', [0.0, 0.0, 0.0]),
            vision_to_cad_quat_wxyz=request.get('vision_to_cad', {}).get('quat_wxyz', [1.0, 0.0, 0.0, 0.0]),
            scene_meshes=scene_meshes,
            use_ground_plane=bool(request.get('use_ground_plane', not args.no_ground_plane)),
            q_current=request.get('q_current', None),
        )
        use_ground_plane = bool(request.get('use_ground_plane', not args.no_ground_plane))
        assembly_dir = request.get('assembly_dir', args.assembly_dir)
    else:
        scene_meshes = load_scene_meshes(args.scene_meshes)
        if args.q_current is None:
            q_current = None
        else:
            q_current = np.array([float(v.strip()) for v in args.q_current.split(',')], dtype=float)

        result, T_base_cad_part = compute_grasp_from_detection(
            grasps_path=args.grasps_path,
            assembly_dir=args.assembly_dir,
            component_id=args.component_id,
            vision_part_pos=parse_xyz(args.vision_part_pos),
            vision_part_quat_wxyz=parse_wxyz(args.vision_part_quat),
            vision_origin=args.vision_origin,
            vision_centroid=parse_xyz(args.vision_centroid),
            vision_to_cad_pos=parse_xyz(args.vision_to_cad_pos),
            vision_to_cad_quat_wxyz=parse_wxyz(args.vision_to_cad_quat),
            scene_meshes=scene_meshes,
            use_ground_plane=(not args.no_ground_plane),
            q_current=q_current,
        )
        use_ground_plane = (not args.no_ground_plane)
        assembly_dir = args.assembly_dir

    out = serialize_result(result, T_base_cad_part)

    print(json.dumps(out, indent=2))
    if args.output_json is not None:
        with open(args.output_json, 'w') as f:
            json.dump(out, f, indent=2)

    if args.visualize:
        result_viz = dict(result)
        result_viz['T_base_gripper_target'] = np.asarray(result['T_base_gripper_target'])
        visualize_selected_grasp(
            result=result_viz,
            assembly_dir=assembly_dir,
            T_base_cad_part=T_base_cad_part,
            scene_meshes=scene_meshes,
            use_ground_plane=use_ground_plane,
        )


if __name__ == '__main__':
    main()
