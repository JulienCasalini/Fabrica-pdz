'''
Online dual-arm assembly planner for the real kuka workcell.

Consumes the offline artifacts produced per assembly (precedence graph, grasp
database, sequence tree, placement) and produces executable joint trajectories
from *observed* poses at runtime — nothing is hardcoded to nominal part poses:

  planner = OnlineAssemblyPlanner(assembly_dir, plan_dir)
  segs = planner.plan_base_placement(q_move, q_hold, observed_part_pose)
  segs = planner.plan_insertion_step(step, q_move, q_hold,
                                     observed_part_pose, observed_base_pose)

Outputs use the same segment format as motion.pkl:
  ['move'|'hold', 'arm'|'gripper', payload, part_id, task]
where arm payloads are (N, ndof) joint waypoints interpolated at 30Hz and
gripper payloads are open ratios. Failures return (None, reason).
'''
import os
os.environ.setdefault('OMP_NUM_THREADS', '1')
import sys
import json
import pickle

project_base_dir = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
sys.path.append(project_base_dir)

import numpy as np
from scipy.spatial.transform import Rotation as R

from assets.load import load_pos_quat_dict
from assets.transform import get_transform_matrix_quat, get_transform_from_path
from planning.robot.util_arm import get_arm_chain, get_ik_target_orientation, get_gripper_pos_quat_from_arm_q
from planning.robot.workcell import get_dual_arm_box, get_assembly_center
from planning.robot.motion_plan_arm import ArmMotionPlanner
from planning.robot.geometry import load_part_meshes
from planning.run_seq_opt import SequenceOptimizer
from planning.config import RETRACT_OPEN_RATIO

TRANSPORT_SPEED = 4.0  # cm/s, matches run_motion_plan
ASSEMBLY_SPEED = 0.3   # cm/s for the final insertion descent
N_INSERTION_TIMESTEPS = 3


def _mat(pos, quat_wxyz):
    return get_transform_matrix_quat(np.asarray(pos, dtype=float), np.asarray(quat_wxyz, dtype=float))


def _pos_quat(mat):
    quat = R.from_matrix(mat[:3, :3]).as_quat()[[3, 0, 1, 2]]
    return mat[:3, 3].copy(), quat


class OnlineAssemblyPlanner:

    def __init__(self, assembly_dir, plan_dir, verbose=False):
        '''
        assembly_dir: assets/<set>/<assembly> (meshes + nominal final poses)
        plan_dir: offline log dir with precedence.pkl, grasps.pkl, tree.pkl/tree_opt.pkl
                  (e.g. a feasible candidate dir from run_placement_sweep)
        '''
        self.assembly_dir = assembly_dir
        self.plan_dir = plan_dir
        self.verbose = verbose

        with open(os.path.join(plan_dir, 'precedence.pkl'), 'rb') as f:
            self.G_preced = pickle.load(f)
        if os.environ.get('FABRICA_INSERTION_WINDOW'):
            # must match the grasp database: only the insertion segment is planned
            from assets.transform import truncate_path_to_window
            window = float(os.environ['FABRICA_INSERTION_WINDOW'])
            for node in self.G_preced.nodes:
                if self.G_preced.nodes[node].get('path') is not None:
                    self.G_preced.nodes[node]['path'] = truncate_path_to_window(self.G_preced.nodes[node]['path'], window)
        with open(os.path.join(plan_dir, 'grasps.pkl'), 'rb') as f:
            grasp_data = pickle.load(f)
        tree_path = os.path.join(plan_dir, 'tree_opt.pkl')
        if not os.path.exists(tree_path):
            tree_path = os.path.join(plan_dir, 'tree.pkl')
        with open(tree_path, 'rb') as f:
            tree = pickle.load(f)

        self.arm_type = grasp_data['arm']
        self.gripper_type = grasp_data['gripper']
        self.has_ft_sensor = grasp_data['ft_sensor']

        # assembly sequence in assembly order; each step: (part_move, part_hold), (grasps_move, grasp_hold)
        seq_optimizer = SequenceOptimizer(self.G_preced, grasp_data)
        sequence, grasps_sequence = seq_optimizer.get_sequence(tree)
        if sequence is None:
            raise RuntimeError(f'no feasible sequence in {tree_path}')
        self.sequence = sequence[::-1]
        self.grasps_sequence = grasps_sequence[::-1]

        # nominal part poses in the plan frame
        pos_d, quat_d = load_pos_quat_dict(assembly_dir, transform='final')
        center = get_assembly_center(self.arm_type)
        self.nominal_pose = {pid: _mat(np.asarray(p) + center, quat_d[pid]) for pid, p in pos_d.items()}

        part_meshes = load_part_meshes(assembly_dir, transform='none')
        self.part_meshes = {k[4:]: v for k, v in part_meshes.items()}
        self.part_ids = list(self.part_meshes.keys())
        moved_parts = set(s[0] for s in self.sequence)
        base_candidates = set(self.part_ids) - moved_parts
        assert len(base_candidates) == 1, f'expected one base part, got {base_candidates}'
        self.base_part = next(iter(base_candidates))

        # arms and motion planners
        self.chains = {'move': get_arm_chain(self.arm_type, 'move'),
                       'hold': get_arm_chain(self.arm_type, 'hold')}
        box_move, box_hold = get_dual_arm_box(self.arm_type)
        self.planners = {
            'move': ArmMotionPlanner(self.chains['move'], self.gripper_type, self.has_ft_sensor['move'], box_move),
            'hold': ArmMotionPlanner(self.chains['hold'], self.gripper_type, self.has_ft_sensor['hold'], box_hold),
        }

    # ---------- helpers ----------

    def get_sequence(self):
        '''[(part_move, part_hold), ...] in assembly order; base part is placed first by the hold arm.'''
        return list(self.sequence)

    def _gripper_pose_fk(self, motion_type, q):
        pos, quat = get_gripper_pos_quat_from_arm_q(self.chains[motion_type], np.asarray(q, dtype=float),
                                                    self.gripper_type, has_ft_sensor=self.has_ft_sensor[motion_type])
        return _mat(pos, quat)

    def _grasp_in_gripper(self, motion_type, q, observed_part_pose):
        '''gripper->part transform implied by the current joints and the observed part pose'''
        return np.linalg.inv(self._gripper_pose_fk(motion_type, q)) @ observed_part_pose

    def _base_delta(self, observed_base_pose):
        '''transform mapping nominal plan frame to the observed assembly frame'''
        return observed_base_pose @ np.linalg.inv(self.nominal_pose[self.base_part])

    def _ik(self, motion_type, gripper_pose, q_seed):
        pos, quat = _pos_quat(gripper_pose)
        ori = get_ik_target_orientation(self.chains[motion_type], self.gripper_type, quat)
        q = self.planners[motion_type].inverse_kinematics(pos, ori, q_init=np.asarray(q_seed, dtype=float),
                                                          optimizer='least_squares', regularization_parameter=1.0)
        return q

    def _scene_meshes(self, parts_placed, observed_base_pose, exclude=()):
        '''world meshes of placed parts (rigid with the observed base) for collision checking'''
        delta = self._base_delta(observed_base_pose)
        meshes = []
        for pid in parts_placed:
            if pid in exclude:
                continue
            m = self.part_meshes[pid].copy()
            m.apply_transform(delta @ self.nominal_pose[pid])
            meshes.append(m)
        return meshes

    def _grasp_open_ratios(self, grasp):
        open_ratio = grasp.open_ratio
        return open_ratio, min(open_ratio + RETRACT_OPEN_RATIO, 1.0)

    # ---------- public API ----------

    def plan_base_placement(self, q_move, q_hold, observed_part_pose, target_base_pose=None):
        '''
        The hold arm already grips the base part (pose observed by camera).
        Plan its transport to the target pose (default: nominal placement).
        Returns (segments, None) or (None, reason).
        '''
        q_move = np.asarray(q_move, dtype=float)
        q_hold = np.asarray(q_hold, dtype=float)
        base = self.base_part
        if target_base_pose is None:
            target_base_pose = self.nominal_pose[base]

        grasp_in_gripper = self._grasp_in_gripper('hold', q_hold, observed_part_pose)
        gripper_goal = target_base_pose @ np.linalg.inv(grasp_in_gripper)
        db_grasp_hold = self.grasps_sequence[0][1]
        # seed from the database grasp config so the placement ends on the same IK
        # branch the grasp-pair validation used (a different elbow branch can block
        # the following insertion); fall back to the current config as seed
        q_goal = self._ik('hold', gripper_goal, db_grasp_hold.arm_q)
        if q_goal is None:
            q_goal = self._ik('hold', gripper_goal, q_hold)
        if q_goal is None:
            return None, 'IK infeasible for base placement goal'
        open_ratio, _ = self._grasp_open_ratios(db_grasp_hold)

        part_mesh_current = self.part_meshes[base].copy()
        part_mesh_current.apply_transform(observed_part_pose)
        gripper_pose_current = self._gripper_pose_fk('hold', q_hold)

        try:
            path = self.planners['hold'].plan_path_with_grasp(
                q_hold, q_goal,
                move_pickup_mesh=part_mesh_current, gripper_pickup_transform=gripper_pose_current,
                still_meshes=[], open_ratio=open_ratio,
                arm_chain_other=self.chains['move'], arm_q_other=q_move, open_ratio_other=1.0,
                has_ft_sensor_other=self.has_ft_sensor['move'],
                retract_start=np.array([0., 0., 1.]), retract_goal=np.array([0., 0., 1.]),
                max_speed=TRANSPORT_SPEED, verbose=self.verbose)
        except AssertionError as e:
            return None, f'base transport infeasible: {e}'
        if path is None:
            return None, 'motion planning failed for base transport'

        segments = [['hold', 'arm', np.asarray(path), base, 'transport']]
        return segments, None

    def plan_insertion_step(self, step, q_move, q_hold, observed_part_pose, observed_base_pose,
                            grasp_override=None, q_move_during_hold_regrip=None):
        '''
        Plan one insertion step (0-based index into get_sequence()).
        - q_move/q_hold: current joint configs (full chain vectors or active; full expected)
        - observed_part_pose: 4x4 world pose of the part in the move gripper
        - observed_base_pose: 4x4 world pose of the assembly base part on the table
        - grasp_override: optional gripper->part 4x4 replacing the implied grasp
        - q_move_during_hold_regrip: where the move arm sits while the hold arm re-grips
          (defaults to q_move; pass its retreated/rest config when the move arm is away,
          which is the realistic execution order)
        Returns (segments, None) or (None, reason). Segments include hold-arm
        re-grip choreography whenever the database hold grasp changes.
        '''
        q_move = np.asarray(q_move, dtype=float)
        q_hold = np.asarray(q_hold, dtype=float)
        q_move_regrip = q_move if q_move_during_hold_regrip is None else np.asarray(q_move_during_hold_regrip, dtype=float)
        (part_move, part_hold), (grasps_move, grasp_hold) = self.sequence[step], self.grasps_sequence[step]
        delta = self._base_delta(observed_base_pose)
        parts_placed = [self.base_part] + [self.sequence[i][0] for i in range(step)]
        segments = []

        # --- hold arm: establish (or change to) this step's hold grasp ---
        hold_grasp_pose_nominal = _mat(grasp_hold.pos, grasp_hold.quat)
        hold_gripper_goal = delta @ hold_grasp_pose_nominal
        hold_open, hold_open_retract = self._grasp_open_ratios(grasp_hold)

        current_hold_pose = self._gripper_pose_fk('hold', q_hold)
        hold_needs_move = not np.allclose(current_hold_pose, hold_gripper_goal, atol=0.5)
        q_hold_goal = q_hold
        if hold_needs_move:
            q_hold_goal = self._ik('hold', hold_gripper_goal, grasp_hold.arm_q)
            if q_hold_goal is None:
                return None, f'IK infeasible for hold grasp of part {part_hold} (step {step})'
            scene = self._scene_meshes(parts_placed, observed_base_pose)
            # back off along each grasp's approach axis (gripper +z points at the part)
            fk_hold = self.chains['hold'].forward_kinematics(q_hold)
            retract_start = -fk_hold[:3, 2] / np.linalg.norm(fk_hold[:3, 2])
            retract_goal = -hold_gripper_goal[:3, 2] / np.linalg.norm(hold_gripper_goal[:3, 2])
            try:
                path1, path2 = self.planners['hold'].plan_path_switch(
                    q_hold, q_hold_goal, part_meshes=scene,
                    open_ratio=hold_open_retract, open_ratio_next=hold_open_retract,
                    arm_chain_other=self.chains['move'], arm_q_other=q_move_regrip, open_ratio_other=1.0,
                    has_ft_sensor_other=self.has_ft_sensor['move'],
                    retract_start=retract_start, retract_goal=retract_goal,
                    max_speed=TRANSPORT_SPEED, verbose=self.verbose)
            except AssertionError as e:
                return None, f'hold re-grip infeasible (step {step}): {e}'
            if path1 is None:
                return None, f'motion planning failed for hold re-grip (step {step})'
            segments.append(['hold', 'gripper', hold_open_retract, None, 'open'])
            segments.append(['hold', 'arm', np.asarray(path1), None, 'switch'])
            if path2 is not None and len(path2) > 0:
                segments.append(['hold', 'arm', np.asarray(path2), None, 'switch'])
            segments.append(['hold', 'gripper', hold_open, None, 'close'])

        # --- move arm: transport the gripped part to the retracted insertion pose ---
        if grasp_override is not None:
            grasp_in_gripper = np.asarray(grasp_override, dtype=float)
        else:
            grasp_in_gripper = self._grasp_in_gripper('move', q_move, observed_part_pose)

        # insertion approach poses: nominal disassembly path of the part, reversed, under the observed delta
        path_nominal = self.G_preced.nodes[part_move]['path']
        if path_nominal is None:
            # part with no disassembly path (secondary base): place straight down from a 5cm lift
            lift = np.eye(4); lift[2, 3] = 5.0
            part_transforms = [self.nominal_pose[part_move], lift @ self.nominal_pose[part_move]]
        else:
            part_transforms = get_transform_from_path(np.asarray(path_nominal, dtype=float), n_sample=N_INSERTION_TIMESTEPS)
        part_pose_final = delta @ part_transforms[0]
        part_pose_retracted = delta @ part_transforms[-1]

        move_open, move_open_retract = self._grasp_open_ratios(grasps_move[0])

        q_move_targets = []
        q_seed = grasps_move[-1].arm_q
        for part_pose in [part_pose_retracted] + [delta @ t for t in part_transforms[::-1][1:]]:
            gripper_target = part_pose @ np.linalg.inv(grasp_in_gripper)
            q_t = self._ik('move', gripper_target, q_seed)
            if q_t is None:
                return None, f'IK infeasible along insertion path of part {part_move} (step {step})'
            q_move_targets.append(q_t)
            q_seed = q_t

        part_mesh_current = self.part_meshes[part_move].copy()
        part_mesh_current.apply_transform(observed_part_pose)
        gripper_pose_current = self._gripper_pose_fk('move', q_move)
        scene = self._scene_meshes(parts_placed, observed_base_pose)

        try:
            path = self.planners['move'].plan_path_with_grasp(
                q_move, q_move_targets[0],
                move_pickup_mesh=part_mesh_current, gripper_pickup_transform=gripper_pose_current,
                still_meshes=scene, open_ratio=move_open,
                arm_chain_other=self.chains['hold'], arm_q_other=q_hold_goal, open_ratio_other=hold_open,
                has_ft_sensor_other=self.has_ft_sensor['hold'],
                retract_start=np.array([0., 0., 1.]), retract_goal=self._insertion_retract_dir(part_transforms),
                max_speed=TRANSPORT_SPEED, verbose=self.verbose)
        except AssertionError as e:
            return None, f'transport of part {part_move} infeasible (step {step}): {e}'
        if path is None:
            return None, f'motion planning failed transporting part {part_move} (step {step})'
        segments.append(['move', 'arm', np.asarray(path), part_move, 'transport'])

        # --- move arm: insertion descent (straight, slow) ---
        insertion_path = [q_move_targets[0]]
        for q_a, q_b in zip(q_move_targets[:-1], q_move_targets[1:]):
            seg = self.planners['move'].plan_path_straight(q_a, q_b, open_ratio=move_open,
                                                           max_speed=ASSEMBLY_SPEED, sanity_check=False,
                                                           verbose=self.verbose)
            if seg is None:
                return None, f'straight insertion path failed for part {part_move} (step {step})'
            insertion_path.extend(list(seg)[1:])
        segments.append(['move', 'arm', np.asarray(insertion_path), part_move, 'assembly'])

        # release and retract clear of the part
        segments.append(['move', 'gripper', move_open_retract, None, 'open'])
        return segments, None

    def _insertion_retract_dir(self, part_transforms):
        d = part_transforms[-1][:3, 3] - part_transforms[0][:3, 3]
        n = np.linalg.norm(d)
        return d / n if n > 1e-9 else np.array([0., 0., 1.])
