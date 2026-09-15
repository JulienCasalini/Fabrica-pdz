"""Online correction of every pickup for a misplaced ArUco fixture.

Before execution, each pickup becomes a corrected free-space approach to a pose 5 cm above
the grasp, a vertical descent, the existing gripper close, a vertical lift, and a continuous
blend back into nominal transport.  The executor remains a generic motion.pkl consumer.

Never touches the source --log-dir: reads precedence.pkl, grasps.pkl, tree*.pkl,
fixture/pickup.json and motion.pkl read-only, and writes a patched motion.pkl plus
correction_report.json into a fresh --out-dir only. Each corrected grasp target is re-solved
by _resolve_pickup_q_least_motion: the
corrected pickup pose (get_pickup_gripper_pose, the exact offline function) is fed to IK from
N seeds clustered on the nominal arm_q already stored in motion.pkl, and the FK-valid
solution CLOSEST to that nominal in joint space wins (least arm motion). This replaces a bare
run_motion_plan.get_pickup_arm_q, which returns the first converging IK restart and -- for a
near-singular nominal -- was observed to flip an IK branch (100+ deg on a wrist joint) for a
few-mm fixture correction. Corrected hover/descent/lift waypoints use sequential regularized
IK on that branch. Modified paths retain the existing robot/workcell collision sanity check;
full-scene, dense-edge, and singularity hardening remains future Task 7.

--correction points at a JSON file (written by the separate, ROS-based
fixture-relocation-scan package) shaped:
    {"dx_m": <float>, "dy_m": <float>, "dyaw_rad": <float>}
the SE(2) delta between the fixture's real and nominal pose, in the `world` frame, metres and
radians.

Locating target segments in motion.pkl: hold arm only ever gets exactly one
'transport'/active_part=None entry before it starts carrying a part (its single pickup); the
other one (final home return) comes much later and is irrelevant here. Move arm gets exactly
one 'switch'/active_part=None entry per assembly step (its own pickup that step); a 'switch' may
be split into two path entries around a gripper-open command when the pickup grasp needs a
different aperture than whatever the gripper was already at -- only the *last* such entry per
step ends at pickup_q_move and needs replacing. Boundaries come from a hash-bound
motion_semantics.json or reviewed legacy manifest. Tag scans reconstruct the grasp/part
correspondence and must match that manifest exactly.

Fails closed: aborts before any IK/planning if the correction exceeds MAX_TRANSLATION_M /
MAX_YAW_RAD (the small-deviation assumption this whole approach relies on); aborts (raises) if
any corrected IK solve or the replanned approach path fails; and aborts if the least-motion
corrected target exceeds the configured total joint-space rotation guard from the nominal
config -- rather than falling back to something unvalidated.

PARALLELIZATION: move pickups are processed by default on worker processes (the hold pickup
stays serial), using ProcessPoolExecutor with a spawn context rather than threads. Threading was tried first and
measured to give no speedup (sometimes a regression) on real hardware-derived data: the dominant
per-pickup cost, `_blend_lift_to_continuation`'s RRT-Connect search, is pure Python with no C
extension, so it holds the GIL almost continuously. Each worker process builds its OWN
arm_chain/ArmMotionPlanner (via the `_worker_init` pool initializer) rather than receiving one
from the parent: both are unpicklable (ikpy compiles FK/Jacobian via sympy.lambdify, producing
closures that cannot cross a process boundary), and ArmMotionPlanner additionally owns mutable
trimesh.CollisionManager state that must not be touched from more than one worker at a time.
`spawn` (not the platform-default `fork` on Linux) is used explicitly: forking after
trimesh/python-fcl/sympy have already loaded native/compiled state is a known hazard class that
spawn avoids by starting each worker from a clean interpreter. Per-worker startup (interpreter +
import + chain + planner) measured ~0.9-1.0s, paid once per worker process, against ~15-100s/
pickup of IK+collision+planning work. See docs/PARALLELIZATION_PLAN.md (Revision 2) for the full
design/requirements/test plan.
  --serial                 disable the default parallel move-pickup processing
  --n-workers N            worker process count (default: one per move pickup)
  FABRICA_FORCE_SERIAL=1   ignore --parallel, force the serial path (emergency rollback)

Run in the fabrica-kuka-pdz8 conda env:
    conda run -n fabrica-kuka-pdz8 python -m planning.patch_motion_for_fixture_correction \\
        --log-dir logs/kuka_pdz8_cm_aruco/plumbers_block_new_3 \\
        --assembly-dir assets/fabrica/plumbers_block \\
        --correction logs/kuka_pdz8_cm_aruco/plumbers_block_new_3/fixture/fixture_pose_correction.json \\
        --out-dir /tmp/plumbers_block_new_3_corrected
"""

import argparse
import json
import multiprocessing
import os
import pickle
import sys
import time
from concurrent.futures import ProcessPoolExecutor, as_completed
from dataclasses import asdict, dataclass
from math import degrees, hypot, radians

project_base_dir = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
sys.path.append(project_base_dir)

import numpy as np
import trimesh
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation, Slerp

from assets.load import load_pos_quat_dict
from assets.transform import get_transform_matrix, get_transform_matrix_quat, mat_to_pos_quat
from planning.robot.motion_plan_arm import ArmMotionPlanner, _global_rng_frozen, interpolate_qs
from planning.robot.ik.inverse_kinematics import inverse_kinematic_optimization
from planning.robot.util_arm import get_arm_chain, get_ft_pos_from_gripper_pos_quat, get_ik_target_orientation
from planning.robot.workcell import get_assembly_center, get_dual_arm_box
from planning.config import RETRACT_DELTA_FAR, STOMP_ENABLED
from planning.run_motion_plan import get_pickup_gripper_pose
from planning.run_seq_opt import SequenceOptimizer
from planning.run_seq_plan import SequencePlanner
from planning.utils.fixture_correction_paths import (
    HOVER_HEIGHT_CM,
    corrected_hover_pose,
    retarget_path_endpoint,
    transform_pose_by_board_delta,
    vertical_pose_path,
)
from planning.utils.fixture_world_frame import world_delta_to_board_delta
from planning.utils.motion_semantics import load_and_validate_semantics, motion_sha256

# small-deviation bound: refuse to even attempt IK/planning past this (see module docstring).
# Disabled at user request (2026-09-14): accept any translation/rotation.
MAX_TRANSLATION_M = float('inf')
MAX_YAW_RAD = float('inf')

# --- corrected-pickup IK re-solve (option A of the 2026-09-07 review) --------------------
# The bare run_motion_plan.get_pickup_arm_q returns the FIRST IK restart that converges, not
# the branch closest to the seed. For a near-singular nominal config that can be a different
# IK branch with a joint or two flipped -- observed on plumbers_block_new_3: A5/A6/A7 ~115-166
# deg off the nominal for a 5 mm / 0 deg fixture correction. Instead we solve from N seeds
# clustered on the nominal config (single local solve each, no noise walk) and keep the
# FK-valid solution with the smallest joint-space distance to nominal (least arm motion).
N_PICKUP_IK_SEEDS = 16          # nominal + (N-1) small perturbations of it
PICKUP_IK_SEED_NOISE_RAD = 0.15  # +/- uniform per active joint on the perturbed seeds
PICKUP_IK_SEED_RESTARTS = 3      # local restarts per seed (ikpy default; NOT the 20-noise walk)
N_PICKUP_IK_SPACE_FILL_SEEDS = 64  # deterministic Latin-hypercube coverage of all limits
CONTINUATION_MAX_TRANSLATION_CM = 1.0
# Match the nominal pickup-retract solver: solve Cartesian IK at 5 mm knots, then
# interpolate the accepted joint path to the 1 mm execution cadence.  Solving every
# execution sample independently made a corrected part-4 pickup choose a 4 deg A5
# excursion for its very first 1 mm lift target.
VERTICAL_IK_KNOT_STEP_CM = RETRACT_DELTA_FAR
VERTICAL_EXECUTION_STEP_CM = 0.10
# A local vertical retract should never need a multi-degree change at one 5 mm IK
# knot.  This is a hard hardware gate, not a smoothing preference.
MAX_VERTICAL_IK_JOINT_STEP_RAD = radians(2.0)
# Pinocchio's scaled-Jacobian sigma_min / sigma_max metric.  It is deliberately
# evaluated at every accepted knot; reject rather than command a local retreat
# through a genuinely ill-conditioned posture.
MIN_VERTICAL_IK_INV_CONDITION = 0.02
# Cap on a single step across the lift_active -> transformed_remainder splice (see
# _bridge_lift_seam): lift_active is a fine, uniformly-resampled local retreat (~0.1 cm/step),
# while transformed_remainder inherits whatever spacing the offline-recorded nominal lift
# trajectory happened to have right after its hover point -- observed up to ~2.5 cm in one
# waypoint on plumbers_block_new_3. The executor has no per-step distance cap, so an unbridged
# gap this size is played back as a genuine, brief high-velocity spike right at liftoff.
LIFT_SEAM_STEP_MAX_CM = 0.3
# The Cartesian seam bridge used to choose its subdivision count from translation
# alone.  A corrected fixture can also leave a substantial TCP orientation delta
# at the handoff to the nominal tail; SLERP without an angular bound would put all
# of that rotation into however many translation samples happen to be needed.
LIFT_SEAM_ROTATION_STEP_MAX_DEG = 2.0
# Flat planar margin (cm) required between the held part's own oriented footprint and the
# fixture's footprint -- both footprints are the REAL mesh geometry (see
# _transform_lift_remainder), both evaluated in the CORRECTED (post-correction) frame, so this
# only needs to cover modelling slack (mesh-vs-real-part tolerance, IK-solve residual between the
# algebraic transform target and the actually-resolved pose, not-yet-picked neighboring parts
# sitting just past the fixture edge), not the part's own extent -- that's already the oriented
# hull, not a point, and not the correction's own translation magnitude -- both hulls being
# compared already live in the same (corrected) frame, so there is no "path stays close to fixed
# geometry for longer" effect left to compensate for.
FIXTURE_CLEAR_MARGIN_CM = 5.0
# fixture/*.stl in a plan's log-dir is authored in mm; arm_chain FK (and every other length in
# this module) is in cm.
FIXTURE_MESH_SCALE_TO_CM = 0.1
FIXTURE_MESH_RELATIVE_PATH = os.path.join('fixture', 'fixture_body.stl')


def _transform_hull_xy_se2(hull_xy, dx_cm, dy_cm, dyaw):
    """`hull_xy` (N, 2) rotated by `dyaw` about the table-frame origin and translated by
    `(dx_cm, dy_cm)` -- the same SE(2) board correction applied to the fixture's own footprint,
    so it can be compared against the held part's ACTUAL (also-corrected) footprint in one
    consistent, corrected frame instead of relying on a nominal-frame invariance argument."""
    c, s = np.cos(dyaw), np.sin(dyaw)
    rot = np.array([[c, -s], [s, c]])
    return hull_xy @ rot.T + np.array([dx_cm, dy_cm])


def _mesh_convex_hull_xy(mesh_path, scale_to_cm=1.0):
    """CCW-ordered 2D convex hull (N, 2) of a mesh's vertices projected onto XY, in cm."""
    mesh = trimesh.load(mesh_path, force='mesh')
    verts_xy = np.asarray(mesh.vertices, dtype=float)[:, :2] * scale_to_cm
    hull = ConvexHull(verts_xy)
    return verts_xy[hull.vertices]


def _edge_normals_2d(poly_xy):
    edges = np.roll(poly_xy, -1, axis=0) - poly_xy
    normals = np.stack([-edges[:, 1], edges[:, 0]], axis=1)
    return normals / np.clip(np.linalg.norm(normals, axis=1, keepdims=True), 1e-12, None)


def _convex_polygon_gap_cm(poly_a_xy, poly_b_xy):
    """Separating-axis gap (cm) between two convex 2D polygons: the max, over candidate axes
    (every edge normal of both polygons), of the gap between the two point sets' projections
    onto that axis. Whenever positive it is a valid Euclidean-distance LOWER BOUND -- projecting
    onto any axis can only shrink true distances, never grow them -- so it's adequate for a
    margin threshold even though it isn't always the exact minimum distance between two disjoint
    convex polygons (the true closest pair can be a vertex-vertex pair off every edge normal)."""
    axes = np.vstack([_edge_normals_2d(poly_a_xy), _edge_normals_2d(poly_b_xy)])
    proj_a, proj_b = poly_a_xy @ axes.T, poly_b_xy @ axes.T  # (n_a, n_axes), (n_b, n_axes)
    gaps = np.maximum(proj_b.min(axis=0) - proj_a.max(axis=0),
                      proj_a.min(axis=0) - proj_b.max(axis=0))
    return float(gaps.max())


def _oriented_hull_xy(hull_local_xy, pose):
    """`hull_local_xy` (N, 2), an object-local-frame convex hull, transformed by 4x4 `pose` and
    re-projected to XY. Re-hulls after the projection since an arbitrary 3D rotation of a planar
    XY hull is not itself guaranteed convex-hull-ordered in the new XY projection."""
    local_xyz = np.hstack([hull_local_xy, np.zeros((len(hull_local_xy), 1))])
    world_xyz = local_xyz @ pose[:3, :3].T + pose[:3, 3]
    hull = ConvexHull(world_xyz[:, :2])
    return world_xyz[hull.vertices, :2]
CONTINUATION_MAX_ROTATION_DEG = 1.0
# The lift->continuation blend is planned directly in joint space (empty scene, no held-part
# or other-arm meshes needed for this reconnect) via ArmMotionPlanner.plan_path_with_grasp --
# the same planner run_motion_plan.py uses for every other part-in-hand transport segment.
CONTINUATION_MAX_SPEED_CM_S = 4
# Combined Euclidean (L2) norm across all seven active-joint deltas.  This deliberately permits
# substantial distributed joint motion after interactive candidate review while retaining a
# last-resort guard against extreme IK branch changes.
MAX_PICKUP_Q_DRIFT_RAD = radians(300)
# Purely advisory: log (don't fail) when the closest branch drifts past this.
PICKUP_Q_DRIFT_WARN_RAD = radians(10)


@dataclass(frozen=True)
class PickupIkCandidate:
    """One FK-valid corrected-pickup configuration, ranked for human review."""
    q_active: list
    source: str
    seed_index: int
    position_error_cm: float
    rotation_error: float
    inv_condition: float | None
    wrapped_distance: float
    manipulability_score: float = 0.0
    distance_score: float = 0.0
    score: float = 0.0
# TODO(B): STOMP-polish each replanned approach path (least-motion IK winner -> straight
# line) with the singularity / length / limit cost, mirroring
# ArmMotionPlanner.recover_transport_path / _make_stomp_cost_state_fn. Needs a real
# get_fns collision_fn built from the per-step scene (other parts at their current poses,
# fixture, table, the parked other arm) -- that context is not assembled here yet. See
# docs/TODO.md "Live fixture relocation -- STOMP-polish the corrected pickup approach".


def _apply_board_delta(entry_cm_rad, dx_cm, dy_cm, dyaw):
    x, y, z, rx, ry, rz = entry_cm_rad
    c, s = np.cos(dyaw), np.sin(dyaw)
    return [c * x - s * y + dx_cm, s * x + c * y + dy_cm, z, rx, ry, rz + dyaw]


def _corrected_pickup_ik_target(motion_planner, grasp, pickup_pose, final_pose, has_ft_sensor):
    """(pos, ori) IK target for a corrected pickup grasp -- the exact target
    run_motion_plan.get_pickup_arm_q feeds to inverse_kinematics, factored out so it can be
    driven from many seeds. `pos` is in centimetres (arm_chain FK units); `ori` is a 3x3."""
    gripper_pickup_pose = get_pickup_gripper_pose(grasp, pickup_pose, final_pose, lift=0)
    gripper_pickup_pos, gripper_pickup_quat = mat_to_pos_quat(gripper_pickup_pose)
    gripper_pickup_ori = get_ik_target_orientation(
        motion_planner.arm_chain, motion_planner.gripper_type, gripper_pickup_quat)
    if has_ft_sensor:
        gripper_pickup_pos = get_ft_pos_from_gripper_pos_quat(
            motion_planner.gripper_type, gripper_pickup_pos, gripper_pickup_quat)
    return gripper_pickup_pos, gripper_pickup_ori


def _wrapped_distance(q_active, nominal_active, bounds):
    """RMS wrapped joint displacement, normalized by each joint's allowed span."""
    delta = np.arctan2(np.sin(q_active - nominal_active), np.cos(q_active - nominal_active))
    spans = np.maximum(bounds[:, 1] - bounds[:, 0], 1e-9)
    return float(np.sqrt(np.mean((delta / spans) ** 2)))


def _pickup_candidate_seeds(arm_chain, nominal_active, bounds):
    """Deterministic local plus space-filling starts; no global RNG side effects."""
    rng = np.random.default_rng(0)
    local = [np.asarray(nominal_active, dtype=float)]
    for _ in range(N_PICKUP_IK_SEEDS - 1):
        local.append(np.clip(
            nominal_active + rng.uniform(-PICKUP_IK_SEED_NOISE_RAD,
                                         PICKUP_IK_SEED_NOISE_RAD,
                                         size=len(nominal_active)),
            bounds[:, 0], bounds[:, 1]))
    # Latin hypercube gives every joint a stratified full-range sample while keeping the
    # search fixed-size and reproducible (unlike an unbounded random restart walk).
    # A small deterministic Latin hypercube without a scipy.stats dependency.  Permuting
    # each column makes every per-joint stratum occur exactly once.
    space_rng = np.random.default_rng(20260907)
    count, dims = N_PICKUP_IK_SPACE_FILL_SEEDS, len(nominal_active)
    lhs = np.empty((count, dims), dtype=float)
    for j in range(dims):
        lhs[:, j] = (space_rng.permutation(count) + space_rng.random(count)) / count
    space = bounds[:, 0] + lhs * (bounds[:, 1] - bounds[:, 0])
    return [("local", i, q) for i, q in enumerate(local)] + [
        ("space_fill", i, q) for i, q in enumerate(space)]


def _continuation_candidate(motion_planner, arm_chain, nominal_q_full,
                            start_pos, start_ori, target_pos, target_ori, bounds,
                            return_path=False):
    """Carry a known exact grasp configuration along a short SE(3) target path.

    With `return_path=True`, returns `(path, steps)` -- the full array of intermediate
    active-joint waypoints (including the start), instead of just the final `(q_active, steps)`.
    Used by `pickup_ik_candidates` for the nominal-to-corrected pickup IK continuation."""
    translation_steps = int(np.ceil(np.linalg.norm(target_pos - start_pos) /
                                    CONTINUATION_MAX_TRANSLATION_CM))
    angle_deg = Rotation.from_matrix(start_ori.T @ target_ori).magnitude() * 180.0 / np.pi
    rotation_steps = int(np.ceil(angle_deg / CONTINUATION_MAX_ROTATION_DEG))
    steps = max(1, translation_steps, rotation_steps)
    rotations = Slerp([0.0, 1.0], Rotation.from_matrix([start_ori, target_ori]))(
        np.linspace(0.0, 1.0, steps + 1))
    q_active = np.asarray(arm_chain.active_from_full(nominal_q_full), dtype=float)
    path = [q_active.copy()] if return_path else None

    def residual(q, wanted_pos, wanted_ori):
        fk = arm_chain.forward_kinematics(arm_chain.active_to_full(q))
        # Translation stays in cm (the chain's native unit); rotation is the minimal
        # rotation vector in radians.  The 10 cm scale makes their DLS magnitudes comparable.
        rotation = Rotation.from_matrix(wanted_ori @ fk[:3, :3].T).as_rotvec()
        return np.r_[wanted_pos - fk[:3, 3], 10.0 * rotation]

    def dls_project(q, wanted_pos, wanted_ori):
        """A few finite-difference DLS projections, not a fresh global IK solve."""
        q = q.copy()
        eps, damping = 1e-5, 0.03
        for _ in range(5):
            error = residual(q, wanted_pos, wanted_ori)
            if np.linalg.norm(error) < 1e-5:
                break
            jac = np.empty((6, len(q)))
            for j in range(len(q)):
                q_eps = q.copy()
                q_eps[j] = min(bounds[j, 1], q_eps[j] + eps)
                jac[:, j] = (residual(q_eps, wanted_pos, wanted_ori) - error) / eps
            # residual is target-minus-current, hence the negative sign for this Jacobian.
            dq = -jac.T @ np.linalg.solve(jac @ jac.T + damping ** 2 * np.eye(6), error)
            q = np.clip(q + dq, bounds[:, 0], bounds[:, 1])
        return q

    for i, rotation in enumerate(rotations[1:], start=1):
        t = i / steps
        pos = (1.0 - t) * start_pos + t * target_pos
        target = np.eye(4)
        target[:3, :3], target[:3, 3] = rotation.as_matrix(), pos
        q_full, _ = inverse_kinematic_optimization(
            arm_chain, target, starting_nodes_angles=arm_chain.active_to_full(q_active),
            orientation_mode='all', optimizer='least_squares', regularization_parameter=1.0)
        q_active = np.asarray(arm_chain.active_from_full(q_full), dtype=float)
        q_active = dls_project(q_active, pos, rotation.as_matrix())
        if np.any(q_active < bounds[:, 0] - 1e-6) or np.any(q_active > bounds[:, 1] + 1e-6):
            return None
        fk = arm_chain.forward_kinematics(arm_chain.active_to_full(q_active))
        if (np.linalg.norm(fk[:3, 3] - pos) > 1e-3 or
                1.0 - np.trace(fk[:3, :3].T @ rotation.as_matrix()) / 3.0 > 1e-4):
            return None
        if return_path:
            path.append(q_active.copy())
    if return_path:
        return np.asarray(path, dtype=float), steps
    return q_active, steps


IK_PROGRESS_EVERY = 20  # print a progress line every this many seeds (each seed is a scipy least_squares solve)


def _log_ik_progress(label, phase, seed_i, n_seeds, in_bounds, n_candidates, t0):
    elapsed = time.time() - t0
    rate = seed_i / elapsed if elapsed > 0 else 0.0
    eta = (n_seeds - seed_i) / rate if rate > 0 else float('nan')
    print(f'[patch]   {label}{phase} IK seed {seed_i}/{n_seeds}  '
          f'in_bounds={in_bounds}  FK-valid={n_candidates}  '
          f'elapsed={elapsed:.1f}s  eta={eta:.1f}s')


def pickup_ik_candidates(motion_planner, arm_chain, grasp, pickup_pose, final_pose,
                         nominal_q_full, has_ft_sensor, nominal_pickup_pose=None,
                         progress_label=''):
    """Return distinct FK-valid corrected-pickup IK candidates in review order.

    This intentionally calls the bounded low-level least-squares step directly and then
    applies the patcher's FK tolerances. ``Chain.inverse_kinematics`` has stricter internal
    tolerances than the patcher (and otherwise discards useful review candidates).

    ``progress_label`` (e.g. "hold:3 (pickup 2/5) ") is prefixed onto the periodic seed-search
    progress lines this prints every ``IK_PROGRESS_EVERY`` seeds, so a human watching the log
    can tell which pickup is being searched and roughly how much longer it will take -- this
    loop is the dominant cost of the patch step (up to ~80 seeds x2 regularization passes).
    """
    pos, ori = _corrected_pickup_ik_target(
        motion_planner, grasp, pickup_pose, final_pose, has_ft_sensor)
    target = np.eye(4)
    target[:3, :3], target[:3, 3] = ori, pos
    nominal_full = np.asarray(nominal_q_full, dtype=float)
    nominal_active = np.asarray(arm_chain.active_from_full(nominal_full), dtype=float)
    bounds = np.asarray(arm_chain.get_active_link_bounds(), dtype=float)
    candidates = []
    if nominal_pickup_pose is not None:
        start_pos, start_ori = _corrected_pickup_ik_target(
            motion_planner, grasp, nominal_pickup_pose, final_pose, has_ft_sensor)
        continued = _continuation_candidate(motion_planner, arm_chain, nominal_full,
                                             start_pos, start_ori, pos, ori, bounds)
        if continued is None:
            print('[patch] nominal-to-corrected IK continuation did not remain pose-accurate')
        else:
            q_active, steps = continued
            fk = arm_chain.forward_kinematics(arm_chain.active_to_full(q_active))
            metric = getattr(motion_planner, '_metric', None)
            candidates.append(PickupIkCandidate(
                q_active=q_active.tolist(), source='continuation', seed_index=steps,
                position_error_cm=float(np.linalg.norm(fk[:3, 3] - pos)),
                rotation_error=float(1.0 - np.trace(fk[:3, :3].T @ ori) / 3.0),
                inv_condition=None if metric is None else float(metric.inv_condition(q_active)),
                wrapped_distance=_wrapped_distance(q_active, nominal_active, bounds)))
            print(f'[patch] nominal-to-corrected IK continuation succeeded in {steps} steps')
    seeds = _pickup_candidate_seeds(arm_chain, nominal_active, bounds)
    # Regularization preserves a nearby solution when it exists.  At a singular nominal it
    # can also trap least-squares in a non-zero residual basin; retrying the *same bounded
    # starts* without that pull is still bounded and was the missing path in the 18:31 run.
    for regularization in (1.0, None):
        phase = 'regularized' if regularization is not None else 'unregularized'
        best_position_error = np.inf
        best_rotation_error = np.inf
        in_bounds = 0
        t0 = time.time()
        for seed_i, (source, seed_index, seed_active) in enumerate(seeds, start=1):
            q_full, _ = inverse_kinematic_optimization(
                arm_chain, target,
                starting_nodes_angles=arm_chain.active_to_full(seed_active),
                orientation_mode='all', optimizer='least_squares',
                regularization_parameter=regularization)
            q_active = np.asarray(arm_chain.active_from_full(q_full), dtype=float)
            if np.any(q_active < bounds[:, 0] - 1e-6) or np.any(q_active > bounds[:, 1] + 1e-6):
                pass
            else:
                in_bounds += 1
                fk = arm_chain.forward_kinematics(arm_chain.active_to_full(q_active))
                pos_error = float(np.linalg.norm(fk[:3, 3] - pos))
                rot_error = float(1.0 - np.trace(fk[:3, :3].T @ ori) / 3.0)
                best_position_error = min(best_position_error, pos_error)
                best_rotation_error = min(best_rotation_error, rot_error)
                if pos_error <= 1e-3 and rot_error <= 1e-4 and not any(
                        np.linalg.norm(q_active - np.asarray(c.q_active)) < 1e-3 for c in candidates):
                    metric = getattr(motion_planner, '_metric', None)
                    inv_condition = None if metric is None else float(metric.inv_condition(q_active))
                    candidates.append(PickupIkCandidate(
                        q_active=q_active.tolist(), source=source, seed_index=seed_index,
                        position_error_cm=pos_error, rotation_error=rot_error,
                        inv_condition=inv_condition,
                        wrapped_distance=_wrapped_distance(q_active, nominal_active, bounds),
                    ))
            if seed_i % IK_PROGRESS_EVERY == 0 or seed_i == len(seeds):
                _log_ik_progress(progress_label, phase, seed_i, len(seeds), in_bounds,
                                 len(candidates), t0)
        if candidates:
            break
        print(f'[patch] {phase} pickup IK: 0 FK-valid / {in_bounds}/{len(seeds)} in-bounds; '
              f'best position={best_position_error:.6g} cm (limit 0.001), '
              f'best rotation={best_rotation_error:.6g} (limit 0.0001)')
        if regularization is not None:
            print(f'[patch] retrying {len(seeds)} bounded starts without regularization')
    if not candidates:
        return []
    max_manip = max(c.inv_condition or 0.0 for c in candidates)
    min_dist = min(c.wrapped_distance for c in candidates)
    max_dist = max(c.wrapped_distance for c in candidates)
    ranked = []
    for c in candidates:
        manip = 0.0 if max_manip <= 0.0 else (c.inv_condition or 0.0) / max_manip
        distance = 1.0 if max_dist == min_dist else 1.0 - (c.wrapped_distance - min_dist) / (max_dist - min_dist)
        ranked.append(PickupIkCandidate(**{**asdict(c), 'manipulability_score': manip,
                                             'distance_score': distance,
                                             'score': 0.5 * (manip + distance)}))
    return sorted(ranked, key=lambda c: c.score, reverse=True)


def _resolve_pickup_q_least_motion(motion_planner, arm_chain, grasp, pickup_pose, final_pose,
                                   nominal_q_full, has_ft_sensor, *, part_id, motion_type,
                                   approved_q_active=None):
    """Corrected-pickup IK that returns the FK-valid config CLOSEST to `nominal_q_full` in
    joint space (least arm motion), solved from `N_PICKUP_IK_SEEDS` seeds clustered on the
    nominal. Raises (fails closed) if no seed yields a pose-accurate, in-bounds solution, or
    if the closest such solution is more than `MAX_PICKUP_Q_DRIFT_RAD` from the nominal -- a
    branch flip a small fixture correction should never need. Returns the full-q vector.

    An `approved_q_active` (from the plan-only MoveIt/RViz review) is reused directly: a single
    FK check against the same pose-accuracy/bounds tolerances `pickup_ik_candidates` uses,
    instead of re-running the ~80-seed x2-regularization IK search just to relocate it in a
    freshly recomputed candidate list. Still fails closed if the approved config is no longer
    FK-valid or in-bounds under this invocation's correction."""
    pos, ori = _corrected_pickup_ik_target(motion_planner, grasp, pickup_pose, final_pose, has_ft_sensor)
    bounds = np.asarray(arm_chain.get_active_link_bounds(), dtype=float)
    if approved_q_active is not None:
        approved = np.asarray(approved_q_active, dtype=float)
        if np.any(approved < bounds[:, 0] - 1e-6) or np.any(approved > bounds[:, 1] + 1e-6):
            raise RuntimeError(
                f'[patch_motion_for_fixture_correction] approved pickup candidate for part '
                f'{part_id} ({motion_type}) is out of joint bounds under this correction')
        fk = arm_chain.forward_kinematics(arm_chain.active_to_full(approved))
        pos_error = float(np.linalg.norm(fk[:3, 3] - pos))
        rot_error = float(1.0 - np.trace(fk[:3, :3].T @ ori) / 3.0)
        if pos_error > 1e-3 or rot_error > 1e-4:
            raise RuntimeError(
                f'[patch_motion_for_fixture_correction] approved pickup candidate for part '
                f'{part_id} ({motion_type}) is no longer FK-valid under this correction '
                f'(position_error={pos_error:.6g} cm, rotation_error={rot_error:.6g}; '
                'limits 0.001 cm / 0.0001) -- refusing a stale/rejected selection')
        print(f'[patch] {motion_type} pickup part {part_id}: reused approved candidate directly '
              f'(no IK re-search; position_error={pos_error:.6g} cm, rotation_error={rot_error:.6g})')
        return np.asarray(arm_chain.active_to_full(approved), dtype=float)

    nominal_full = np.asarray(nominal_q_full, dtype=float)
    nominal_active = np.asarray(arm_chain.active_from_full(nominal_full), dtype=float)
    lower, upper = bounds[:, 0], bounds[:, 1]
    n = len(nominal_active)
    rng = np.random.default_rng(0)  # deterministic + private (never the global stream)

    seeds = [nominal_full]
    for _ in range(max(0, N_PICKUP_IK_SEEDS - 1)):
        pert = np.clip(nominal_active + rng.uniform(-PICKUP_IK_SEED_NOISE_RAD,
                                                    PICKUP_IK_SEED_NOISE_RAD, size=n), lower, upper)
        seeds.append(np.asarray(arm_chain.active_to_full(pert), dtype=float))

    print(f'[patch] {motion_type} pickup part {part_id}: no approved candidate -- legacy '
          f'least-motion IK search over {len(seeds)} seeds clustered on nominal')
    best_full, best_d, n_valid = None, np.inf, 0
    t0 = time.time()
    for seed_i, q_seed in enumerate(seeds, start=1):
        q = motion_planner.inverse_kinematics(
            pos, ori, q_init=q_seed, n_restart=PICKUP_IK_SEED_RESTARTS,
            optimizer='least_squares', regularization_parameter=1.0)
        valid = False
        if q is not None:
            q_active = np.asarray(arm_chain.active_from_full(np.asarray(q, dtype=float)), dtype=float)
            if (not np.any(q_active < lower - 1e-6) and not np.any(q_active > upper + 1e-6)):
                fk = arm_chain.forward_kinematics(arm_chain.active_to_full(q_active))
                pos_ok = np.linalg.norm(fk[:3, 3] - pos) <= 1e-3        # < 1e-3 cm (matches reconcile_ik)
                rot_ok = 1.0 - np.trace(fk[:3, :3].T @ ori) / 3.0 <= 1e-4  # < 1e-4 rotation
                valid = pos_ok and rot_ok
        if valid:
            n_valid += 1
            d = float(np.linalg.norm(q_active - nominal_active))
            if d < best_d:
                best_full, best_d = np.asarray(arm_chain.active_to_full(q_active), dtype=float), d
        if seed_i % IK_PROGRESS_EVERY == 0 or seed_i == len(seeds):
            _log_ik_progress(f'{motion_type}:{part_id} ', 'legacy', seed_i, len(seeds),
                             n_valid, n_valid, t0)

    if best_full is None:
        raise RuntimeError(
            f'[patch_motion_for_fixture_correction] corrected pickup IK failed for part '
            f'{part_id} ({motion_type} arm): no pose-accurate, in-bounds solution from '
            f'{len(seeds)} seeds -- refusing to patch')
    if best_d > MAX_PICKUP_Q_DRIFT_RAD:
        raise RuntimeError(
            f'[patch_motion_for_fixture_correction] corrected pickup IK for part {part_id} '
            f'({motion_type} arm) lands {degrees(best_d):.1f} deg from the nominal config '
            f'(> {degrees(MAX_PICKUP_Q_DRIFT_RAD):.0f} deg) across {n_valid} FK-valid seed(s) '
            f'-- the fixture correction is small; this is an IK-branch flip, not a correction. '
            f'Check whether the nominal seed is near-singular or the correction frame is wrong.')
    tag = ' (WARN: large)' if best_d > PICKUP_Q_DRIFT_WARN_RAD else ''
    print(f'[patch] {motion_type} pickup part {part_id}: least-motion IK {degrees(best_d):.2f} '
          f'deg from nominal, {n_valid}/{len(seeds)} seeds FK-valid{tag}')
    return best_full


def _resolve_pose_near_reference(motion_planner, arm_chain, pose, reference_q_full,
                                 *, part_id, motion_type, label):
    """Solve one Cartesian pose while staying on the reference IK branch."""
    reference_full = np.asarray(reference_q_full, dtype=float)
    reference_active = np.asarray(arm_chain.active_from_full(reference_full), dtype=float)
    bounds = np.asarray(arm_chain.get_active_link_bounds(), dtype=float)
    q = motion_planner.inverse_kinematics(
        pose[:3, 3], pose[:3, :3], q_init=reference_full,
        n_restart=PICKUP_IK_SEED_RESTARTS, optimizer='least_squares',
        regularization_parameter=1.0)
    if q is None:
        raise RuntimeError(
            f'[patch_motion_for_fixture_correction] {label} IK failed for part '
            f'{part_id} ({motion_type} arm)')
    q_active = np.asarray(arm_chain.active_from_full(np.asarray(q, dtype=float)), dtype=float)
    if np.any(q_active < bounds[:, 0] - 1e-6) or np.any(q_active > bounds[:, 1] + 1e-6):
        raise RuntimeError(
            f'[patch_motion_for_fixture_correction] {label} IK violates joint limits for '
            f'part {part_id} ({motion_type} arm)')
    result = np.asarray(arm_chain.active_to_full(q_active), dtype=float)
    fk = arm_chain.forward_kinematics(result)
    pos_error = float(np.linalg.norm(fk[:3, 3] - pose[:3, 3]))
    rot_error = float(1.0 - np.trace(fk[:3, :3].T @ pose[:3, :3]) / 3.0)
    drift = float(np.linalg.norm(q_active - reference_active))
    if pos_error > 1e-3 or rot_error > 1e-4:
        raise RuntimeError(
            f'[patch_motion_for_fixture_correction] {label} FK validation failed for part '
            f'{part_id}: position={pos_error:.6f} cm rotation_metric={rot_error:.6g}')
    if drift > MAX_PICKUP_Q_DRIFT_RAD:
        raise RuntimeError(
            f'[patch_motion_for_fixture_correction] {label} IK branch drift for part '
            f'{part_id}: {degrees(drift):.1f} deg')
    return result


def _nominal_hover_seed(paths, record, arm_chain):
    """Use a recorded approach hover, or the closest point on the recorded lift."""
    approach = np.asarray(paths[record['approach_motion_index']][2], dtype=float)
    hover_i = record.get('hover_waypoint_index')
    if hover_i is not None:
        return arm_chain.active_to_full(approach[int(hover_i)])
    grasp_full = arm_chain.active_to_full(approach[int(record['grasp_waypoint_index'])])
    nominal_hover = corrected_hover_pose(arm_chain.forward_kinematics(grasp_full))
    lift = np.asarray(paths[record['lift_motion_index']][2], dtype=float)
    best_i, best_score = 0, np.inf
    for i, q_active in enumerate(lift[:int(record['lift_hover_waypoint_index']) + 1]):
        pose = arm_chain.forward_kinematics(arm_chain.active_to_full(q_active))
        score = float(np.linalg.norm(pose[:3, 3] - nominal_hover[:3, 3]))
        if score < best_score:
            best_i, best_score = i, score
    return arm_chain.active_to_full(lift[best_i])


def _validate_vertical_ik_knot(motion_planner, arm_chain, previous_full, solved_full,
                               *, part_id, motion_type, label):
    """Fail closed on an unsafe nominal-style vertical-retract IK knot."""
    previous = np.asarray(arm_chain.active_from_full(previous_full), dtype=float)
    solved = np.asarray(arm_chain.active_from_full(solved_full), dtype=float)
    max_step = float(np.max(np.abs(solved - previous)))
    if max_step > MAX_VERTICAL_IK_JOINT_STEP_RAD:
        raise RuntimeError(
            f'[patch_motion_for_fixture_correction] {label} for part {part_id} '
            f'({motion_type} arm) changes one joint by {degrees(max_step):.2f} deg '
            f'(limit {degrees(MAX_VERTICAL_IK_JOINT_STEP_RAD):.2f} deg) -- '
            'rejecting local retreat; choose a different pickup IK branch or retreat plan')
    metric = getattr(motion_planner, '_metric', None)
    if metric is not None:
        inv_condition = float(metric.inv_condition(solved))
        if inv_condition < MIN_VERTICAL_IK_INV_CONDITION:
            raise RuntimeError(
                f'[patch_motion_for_fixture_correction] {label} for part {part_id} '
                f'({motion_type} arm) has Jacobian inverse condition {inv_condition:.5f} '
                f'(minimum {MIN_VERTICAL_IK_INV_CONDITION:.5f}) -- rejecting local retreat; '
                'choose a different pickup IK branch or retreat plan')


def _solve_vertical_descent(motion_planner, arm_chain, hover_pose, grasp_pose,
                            corrected_grasp_q_full, *, part_id, motion_type):
    """Create a corrected vertical approach/lift using nominal-style retract knots.

    IK is deliberately solved *upward* from the known grasp, in 5 mm Cartesian
    increments just as ``plan_path_retract`` does for the nominal plan.  The resulting
    continuous lift is joint-interpolated to 1 mm execution samples, then reversed for
    the descent.  This gives the approach and post-close lift byte-identical endpoints,
    while avoiding a fresh full-pose IK solve at every execution millimetre.
    """
    if VERTICAL_IK_KNOT_STEP_CM <= 0.0 or VERTICAL_EXECUTION_STEP_CM <= 0.0:
        raise ValueError('vertical IK knot and execution step sizes must be positive')
    descent_poses = vertical_pose_path(
        hover_pose, grasp_pose, max_step_cm=VERTICAL_IK_KNOT_STEP_CM)
    ascent_poses = descent_poses[::-1]
    solved = [np.asarray(corrected_grasp_q_full, dtype=float)]
    # The grasp itself is the first knot of the commanded lift; reject it too if
    # it is already below the conditioning floor rather than only checking after
    # the first retreat solve.
    _validate_vertical_ik_knot(
        motion_planner, arm_chain, solved[0], solved[0], part_id=part_id,
        motion_type=motion_type, label='vertical retract IK grasp knot')
    for i, pose in enumerate(ascent_poses[1:], start=1):
        solved_full = _resolve_pose_near_reference(
            motion_planner, arm_chain, pose, solved[-1], part_id=part_id,
            motion_type=motion_type, label=f'vertical retract IK knot {i}/{len(ascent_poses) - 1}')
        _validate_vertical_ik_knot(
            motion_planner, arm_chain, solved[-1], solved_full, part_id=part_id,
            motion_type=motion_type, label=f'vertical retract IK knot {i}/{len(ascent_poses) - 1}')
        solved.append(solved_full)

    dense_lift = []
    for q_from, q_to, pose_from, pose_to in zip(
            solved[:-1], solved[1:], ascent_poses[:-1], ascent_poses[1:]):
        distance_cm = float(np.linalg.norm(pose_to[:3, 3] - pose_from[:3, 3]))
        # The 5 mm knots are exact multiples of the 1 mm execution cadence.  The
        # small epsilon prevents binary 0.5/0.1 roundoff from creating a spurious
        # sixth sample on an otherwise five-sample interval.
        segments = max(int(np.ceil(distance_cm / VERTICAL_EXECUTION_STEP_CM - 1e-9)), 1)
        active_segment = interpolate_qs(
            motion_planner.arm_type,
            arm_chain.active_from_full(q_from), arm_chain.active_from_full(q_to), segments)
        if not dense_lift:
            dense_lift.extend(active_segment)
        else:
            dense_lift.extend(active_segment[1:])
    lift = np.asarray(dense_lift, dtype=float)
    return lift[::-1].copy()


def _transform_lift_remainder(motion_planner, arm_chain, original_remainder_active,
                              dx_cm, dy_cm, dyaw, seed_full, *, part_id, motion_type,
                              gripper_to_part=None, part_hull_local_xy=None,
                              fixture_hull_xy_corrected=None, margin_cm=FIXTURE_CLEAR_MARGIN_CM):
    """Transform the post-hover lift waypoints by the fixture SE(2) correction, solving IK
    sequentially from `seed_full` (the already-corrected hover config) so the branch stays
    continuous with the corrected descent -- mirrors `_solve_vertical_descent`'s pattern.

    `original_remainder_active[0]` is the same physical hover waypoint `seed_full` already
    resolves (the lift's recorded hover point), so it is not re-solved: `solved[0]` is seeded
    directly from `seed_full` and the loop starts at `original_remainder_active[1]`.

    If `gripper_to_part`/`part_hull_local_xy`/`fixture_hull_xy_corrected` are given, stops early
    (returning a short `transformed`) at the first waypoint whose ACTUALLY-SOLVED part footprint
    -- FK of the real IK solution, not the algebraic `target_pose` -- clears
    `fixture_hull_xy_corrected` (the fixture hull already rotated/translated by the same
    correction, i.e. its footprint in the corrected frame) by `margin_cm`, AND whose immediately
    following UNTRANSFORMED nominal waypoint (`original_remainder_active[i + 1]`, the exact point
    the caller splices in verbatim as the start of the copied nominal tail) also clears
    `fixture_hull_xy_corrected` by `margin_cm`. The first condition alone is not enough: nominal
    waypoints were recorded against the fixture's nominal (uncorrected) position, so clearing in
    the corrected/transformed frame at `i` does not imply the raw nominal waypoint at `i + 1`
    -- never transformed, never re-solved -- is also clear of the fixture's real, corrected
    footprint. Both sides of both comparisons live in the corrected frame already, so this checks
    the real, physically-reachable corrected path (and the untransformed nominal point it would
    hand off to) against the real, physically-relocated fixture directly -- no nominal-frame
    invariance argument, and no separate index-then-transform pass whose per-point IK solves
    could (via joint-limit clamping, local-minima branch choice, etc.) end up not corresponding
    1:1 with an idealized rigid transform of the nominal waypoints. Returns `(transformed,
    clear_i)` where `clear_i` is the index into `original_remainder_active` of that first clear
    waypoint (whose successor is also fixture-clear), or `(transformed, None)` if the whole
    remainder was consumed without finding such a pair.
    When the three fixture-check args are omitted, behaves exactly as before: transforms every
    waypoint and returns just `transformed` (no clear-index check, no early stop)."""
    check_clearance = fixture_hull_xy_corrected is not None
    remainder = np.asarray(original_remainder_active, dtype=float)
    solved = [np.asarray(seed_full, dtype=float)]
    clear_i = None
    for i, q_active in enumerate(remainder[1:], start=1):
        old_pose = arm_chain.forward_kinematics(arm_chain.active_to_full(q_active))
        target_pose = transform_pose_by_board_delta(old_pose, dx_cm, dy_cm, dyaw)
        solved_full = _resolve_pose_near_reference(
            motion_planner, arm_chain, target_pose, solved[-1], part_id=part_id,
            motion_type=motion_type,
            label=f'lift transform waypoint {i}/{len(remainder) - 1}')
        solved.append(solved_full)
        if check_clearance:
            gripper_pose = arm_chain.forward_kinematics(solved_full)
            part_pose = gripper_pose @ gripper_to_part
            part_hull_xy = _oriented_hull_xy(part_hull_local_xy, part_pose)
            transformed_clear = (
                _convex_polygon_gap_cm(fixture_hull_xy_corrected, part_hull_xy) > margin_cm)
            # This index is only usable as the seam if the UNTRANSFORMED nominal waypoint
            # spliced in right after it (`remainder[i + 1]`, copied in verbatim by the caller)
            # is itself clear of the corrected fixture footprint. Clearing at `i` in the
            # corrected/transformed frame says nothing about that -- nominal waypoints were
            # recorded against the fixture's nominal (uncorrected) position, so the fixture's
            # real, corrected footprint can still overlap the very next nominal waypoint even
            # though the corrected path just cleared it. Without this check the splice could
            # hand the executor a "clear" seam that's actually still over/through the fixture.
            nominal_clear = False
            if transformed_clear and i + 1 < len(remainder):
                nominal_full = arm_chain.active_to_full(remainder[i + 1])
                nominal_part_pose = arm_chain.forward_kinematics(nominal_full) @ gripper_to_part
                nominal_part_hull_xy = _oriented_hull_xy(part_hull_local_xy, nominal_part_pose)
                nominal_clear = (
                    _convex_polygon_gap_cm(fixture_hull_xy_corrected, nominal_part_hull_xy)
                    > margin_cm)
            if transformed_clear and nominal_clear:
                clear_i = i
                break
    transformed = np.asarray([arm_chain.active_from_full(q) for q in solved], dtype=float)
    return (transformed, clear_i) if check_clearance else transformed


def _bridge_lift_seam(motion_planner, arm_chain, q_active_from, q_active_to,
                      *, part_id, motion_type, max_step_cm=LIFT_SEAM_STEP_MAX_CM,
                      max_rotation_step_deg=LIFT_SEAM_ROTATION_STEP_MAX_DEG):
    """Cartesian-interpolated intermediate waypoints between two already-solved active-joint
    configs, if their straight-line TCP translation or orientation gap exceeds
    `max_step_cm` or `max_rotation_step_deg` respectively.

    `lift_active` (a fine, uniformly-resampled local retreat) and `transformed_remainder` (which
    inherits the offline-recorded nominal lift trajectory's own, unrelated waypoint spacing) are
    two independently-generated paths stitched together at a single point -- there is no reason
    their spacing should match at the seam, and observed cases differ by an order of magnitude in
    one step. Subdividing that single step keeps the corrected lift path's cadence continuous
    through the splice, exactly like `_transform_lift_remainder`/`_solve_vertical_descent` already
    do point-to-point elsewhere -- this only adds interpolated waypoints, it does not change
    either endpoint, so it cannot affect `corrected_lift[-1]`/the continuation-exactness check.

    Returns an array of intermediate active-joint waypoints (endpoints excluded); empty if the
    gap is already within `max_step_cm`."""
    from_full = arm_chain.active_to_full(np.asarray(q_active_from, dtype=float))
    to_full = arm_chain.active_to_full(np.asarray(q_active_to, dtype=float))
    from_pose = arm_chain.forward_kinematics(from_full)
    to_pose = arm_chain.forward_kinematics(to_full)
    if max_step_cm <= 0.0 or max_rotation_step_deg <= 0.0:
        raise ValueError('lift seam translation and rotation step limits must be positive')
    gap_cm = float(np.linalg.norm(to_pose[:3, 3] - from_pose[:3, 3]))
    rotation_deg = float(degrees(Rotation.from_matrix(
        to_pose[:3, :3] @ from_pose[:3, :3].T).magnitude()))
    translation_steps = int(np.ceil(gap_cm / max_step_cm))
    rotation_steps = int(np.ceil(rotation_deg / max_rotation_step_deg))
    n = max(translation_steps, rotation_steps)
    if n <= 1:
        return np.empty((0, len(np.asarray(q_active_from, dtype=float))))
    rotations = Slerp([0.0, 1.0], Rotation.from_matrix(
        [from_pose[:3, :3], to_pose[:3, :3]]))(np.linspace(0.0, 1.0, n + 1))
    solved_full = [from_full]
    for i in range(1, n):
        t = i / n
        target = np.eye(4)
        target[:3, :3] = rotations[i].as_matrix()
        target[:3, 3] = (1.0 - t) * from_pose[:3, 3] + t * to_pose[:3, 3]
        solved_full.append(_resolve_pose_near_reference(
            motion_planner, arm_chain, target, solved_full[-1], part_id=part_id,
            motion_type=motion_type,
            label=(f'lift seam bridge {i}/{n - 1} '
                   f'({gap_cm:.2f} cm, {rotation_deg:.2f} deg gap)')))
    return np.asarray([arm_chain.active_from_full(q) for q in solved_full[1:]], dtype=float)


def _direct_lift_reconnect(motion_planner, arm_chain, q_active_from, q_active_to,
                           close_ratio):
    """Return a dense, exact-self-collision-free joint-space reconnect, if one exists.

    This is the cheap first choice once the held part has cleared the fixture: it preserves
    joint-space continuity while transitioning from the corrected IK branch to the recorded
    nominal tail.  ``extend_fn`` uses the planner's 0.01-rad oversampling rule, so every
    intermediate configuration is checked rather than accepting a sparse endpoint chord.
    There are deliberately no fixture, workpiece, or other-arm meshes here: callers may only
    use it after their fixture-clear test.  ``None`` asks the caller to use the existing
    RRT/STOMP fallback instead.
    """
    start = np.asarray(q_active_from, dtype=float)
    goal = np.asarray(q_active_to, dtype=float)
    _, _, extend_fn, collision_fn = motion_planner.get_fns(
        None, None, [], close_ratio, buffered=False, verbose=False)
    if collision_fn(start) or collision_fn(goal):
        return None
    path = np.asarray([start, *extend_fn(start, goal)], dtype=float)
    if len(path) == 0 or not np.allclose(path[-1], goal):
        raise RuntimeError('direct lift reconnect did not reach its requested nominal-tail endpoint')
    if any(collision_fn(q) for q in path):
        return None
    return path


def _blend_lift_to_continuation(motion_planner, arm_chain, transformed_last_full,
                                continuation_q_full, close_ratio, *, seed, target_idx,
                                part_id, motion_type, verbose=False):
    """Joint-space blend from the transformed lift's last waypoint to the original plan's
    continuation config, via ArmMotionPlanner.plan_path_with_grasp (RRT-Connect + STOMP) with
    an empty scene -- the two arms are confirmed far apart during this reconnect, so no
    fixture/part/other-arm collision meshes are needed.  Planning directly in joint space (goal
    is `continuation_q_full`, not a pose to re-solve) means a poorly-conditioned Cartesian-step
    IK blowup structurally cannot happen here, and the planner's own goal-tree seeding pins the
    returned path's last waypoint to `continuation_q_full` exactly -- no separate bridge step
    is needed to reconcile IK branches.

    No retract_start/retract_goal: those exist to physically lift an endpoint off a real support
    surface (table/fixture/part), which cannot apply here since the scene is empty. An endpoint
    that is only within the arm's self-collision *buffer* (not actually intersecting) is instead
    left as-is; plan_path_with_grasp already falls back to unbuffered-only collision checking for
    the whole segment when an endpoint can't clear the buffer, which is what a buffer-marginal
    (but collision-free) transformed-lift/continuation joint config needs here -- a scripted
    Cartesian retract direction has no reason to lead away from a *self*-collision margin and was
    observed to spuriously fail on such an endpoint.

    Reproducibility: the RRT-Connect search (`rrt_connect.random_swap`, stdlib `random.random()`)
    and its post-processing `smooth_path`/`sample_joint_angles_active` (global `np.random`) draw
    from the *global* RNG streams, not `optimize_rng` -- `optimize_rng` only seeds the STOMP
    singularity-optimization step. Left unfrozen, this made `blend_active`/`corrected_lift`
    (and therefore `motion.pkl`) vary run-to-run even with an unchanged `seed`, independent of
    serial-vs-parallel execution (see docs/PARALLELIZATION_PLAN.md risk register). Wrapping the
    call in `_global_rng_frozen` -- the same save/seed/restore helper `motion_plan_arm.py`
    already uses around its own STOMP re-plan attempts -- makes this call deterministic given
    `seed`/`target_idx`, without perturbing the global streams for anything else."""
    blend_seed = 1_000_000 * seed + target_idx
    rng = np.random.default_rng(blend_seed)
    with _global_rng_frozen(blend_seed):
        path_full = motion_planner.plan_path_with_grasp(
            transformed_last_full, continuation_q_full,
            move_pickup_mesh=None, gripper_pickup_transform=None, still_meshes=[],
            open_ratio=close_ratio,
            arm_chain_other=None,
            max_speed=CONTINUATION_MAX_SPEED_CM_S, verbose=verbose,
            optimize_singularity=STOMP_ENABLED,
            optimize_rng=rng)
    if path_full is None:
        raise RuntimeError(
            f'[patch_motion_for_fixture_correction] lift-to-continuation plan failed for part '
            f'{part_id} ({motion_type} arm)')
    return np.asarray([arm_chain.active_from_full(q) for q in path_full], dtype=float)


def _check_collision(motion_planner, path_active, open_ratio, *, part_id, motion_type, label):
    # Full per-step scene validation is Task 7.  This retains the patcher's existing
    # robot/workcell collision sanity check for every newly generated waypoint.
    _, _, _, collision_fn = motion_planner.get_fns(
        None, None, [], open_ratio, buffered=False, verbose=False)
    for i, q in enumerate(np.asarray(path_active, dtype=float)):
        if collision_fn(q):
            raise RuntimeError(
                f'[patch_motion_for_fixture_correction] {label} collision for part '
                f'{part_id} ({motion_type} arm) at waypoint {i}')


def _find_preceding(paths, before_idx, motion_type, body_type):
    """Nearest paths[] entry with matching (motion_type, body_type) at index < before_idx."""
    for i in range(before_idx - 1, -1, -1):
        if paths[i][0] == motion_type and paths[i][1] == body_type:
            return i
    raise LookupError(f'no preceding {motion_type}/{body_type} entry before index {before_idx}')


def _find_continuation_arm_motion(paths, after_idx, motion_type):
    """Nearest paths[] entry with matching motion_type and body_type=='arm' at index >
    after_idx -- the original plan's continuation immediately following the lift. Callers must
    pass the UNMUTATED original paths list (see module docstring / R2 in the requirements doc):
    this is what makes the lift-to-continuation blend target guaranteed collision-free -- it's
    part of the offline plan, not anything this patcher generated."""
    for i in range(after_idx + 1, len(paths)):
        if paths[i][0] == motion_type and paths[i][1] == 'arm':
            return i
    raise LookupError(f'no {motion_type}/arm entry found after index {after_idx} -- '
                       'unexpected motion.pkl structure')


def _find_hold_pickup_index(paths):
    for i, (motion_type, body_type, _, active_part, task) in enumerate(paths):
        if motion_type == 'hold' and body_type == 'arm' and task == 'transport' and active_part is None:
            return i
    raise LookupError('no hold/arm/transport(active_part=None) entry found in motion.pkl -- '
                       'unexpected motion.pkl structure')


def _find_move_pickup_indices(paths):
    """One index per assembly step: the LAST 'move'/'arm'/'switch'(active_part=None) entry in
    each consecutive run before that step's 'move'/'gripper'/'close' entry -- see module
    docstring for why this scan is enough (no commands.pkl replay needed)."""
    groups, current = [], []
    for i, (motion_type, body_type, _, active_part, task) in enumerate(paths):
        if motion_type == 'move' and body_type == 'arm' and task == 'switch' and active_part is None:
            current.append(i)
        elif motion_type == 'move' and body_type == 'gripper' and task == 'close':
            if current:
                groups.append(current)
                current = []
    if current:
        raise LookupError('trailing move/switch group in motion.pkl never closed by a '
                           'move/gripper/close entry -- unexpected motion.pkl structure')
    return [group[-1] for group in groups]


def _other_arm_state_before(paths, before_idx, role):
    """Return the planned idle-arm state in effect before ``paths[before_idx]``."""
    other_role = 'hold' if role == 'move' else 'move'
    for i in range(before_idx - 1, -1, -1):
        if paths[i][0] == other_role and paths[i][1] == 'arm':
            path = np.asarray(paths[i][2], dtype=float)
            if path.ndim == 2 and len(path):
                return path[-1]
    raise LookupError(f'no preceding {other_role}/arm state before motion index {before_idx}')


def _patch_single_pickup(target_idx, motion_planner, arm_chain, ft_sensor, grasp, part_id, *,
                         paths, paths_orig, records_by_approach, pickup_pose_corrected,
                         part_final_pose, approved_candidates, dx_cm, dy_cm, dyaw, seed,
                         assembly_dir, fixture_hull_xy):
    """Process one pickup (hold or move) and return its corrected paths + report entry.

    Reads only `paths`/`paths_orig` (never writes them); callers that fan this out across
    threads must apply the returned `corrected_approach`/`corrected_lift` to `paths` themselves,
    from a single thread (see `_reassemble_results`) -- `motion_planner` is the only argument
    here that must be exclusive to the calling thread (its collision managers are mutable
    instance state, see module docstring).

    NOTE on reproducibility: the grasp/hover IK results (and therefore every `report_entry`
    field derived from them) are deterministic given the same inputs -- reproduced bit-for-bit
    across serial and parallel runs. The lift-to-continuation blend
    (`_blend_lift_to_continuation`, RRT-Connect + STOMP) previously was NOT: it drew from the
    *global* `random`/`np.random` streams (RRT-Connect's `random_swap`, `smooth_path`,
    `sample_joint_angles_active`) instead of a per-call seed, so its waypoint count and exact
    path varied run-to-run even with an unchanged seed (observed pre-existing, not introduced by
    parallelization). `_blend_lift_to_continuation` now freezes those global streams for the
    duration of its call via `_global_rng_frozen(1_000_000 * seed + target_idx)`, so the blend is
    reproducible given the same seed/target_idx too -- see docs/PARALLELIZATION_PLAN.md. Any
    resulting path is still independently collision-checked below regardless."""
    t_start = time.time()
    motion_type = paths[target_idx][0]
    record = records_by_approach.get(target_idx)
    if record is None or record['actor'] != motion_type or str(record['part_id']) != str(part_id):
        raise RuntimeError(
            f'[patch_motion_for_fixture_correction] semantics do not match reconstructed '
            f'pickup at motion[{target_idx}] ({motion_type}, part {part_id})')
    nominal_q_active = paths[target_idx][2][-1]
    nominal_q_full = arm_chain.active_to_full(np.asarray(nominal_q_active, dtype=float))

    desired_grasp_pos, desired_grasp_ori = _corrected_pickup_ik_target(
        motion_planner, grasp, pickup_pose_corrected[part_id],
        part_final_pose[part_id], ft_sensor)
    approved_candidate = approved_candidates.get(f'{motion_type}:{part_id}', {})
    approved_q_active = approved_candidate.get('q_active')
    corrected_grasp_q_full = _resolve_pickup_q_least_motion(
        motion_planner, arm_chain, grasp, pickup_pose_corrected[part_id],
        part_final_pose[part_id], nominal_q_full, ft_sensor,
        part_id=part_id, motion_type=motion_type,
        approved_q_active=approved_q_active,
    )
    t_ik = time.time()
    corrected_grasp_pose = arm_chain.forward_kinematics(corrected_grasp_q_full)
    corrected_hover_target = corrected_hover_pose(corrected_grasp_pose, HOVER_HEIGHT_CM)
    gripper_idx = _find_preceding(paths, target_idx, motion_type, 'gripper')
    open_ratio = paths[gripper_idx][2]
    original_approach = np.asarray(paths[target_idx][2], dtype=float)
    hover_i = record.get('hover_waypoint_index')
    prefix_end = int(hover_i) if hover_i is not None else len(original_approach) - 1
    descent_active = _solve_vertical_descent(
        motion_planner, arm_chain, corrected_hover_target, corrected_grasp_pose,
        corrected_grasp_q_full,
        part_id=part_id, motion_type=motion_type)
    # The nominal-style upward retract is the authority for the hover null-space
    # posture.  Reusing its endpoint makes the reverse descent and post-close lift
    # exactly continuous rather than joining two independently solved hover IK poses.
    corrected_hover_q_full = arm_chain.active_to_full(descent_active[0])
    corrected_hover_pose_fk = arm_chain.forward_kinematics(corrected_hover_q_full)
    corrected_hover_active = np.asarray(
        arm_chain.active_from_full(corrected_hover_q_full), dtype=float)
    incoming_prefix = retarget_path_endpoint(
        original_approach[:prefix_end + 1], corrected_hover_active)
    t_hover = time.time()
    corrected_approach = np.vstack([incoming_prefix, descent_active[1:]])
    _check_collision(
        motion_planner, corrected_approach, open_ratio,
        part_id=part_id, motion_type=motion_type, label='corrected approach/descent')
    t_descent = time.time()

    lift_idx = int(record['lift_motion_index'])
    original_lift = np.asarray(paths_orig[lift_idx][2], dtype=float)
    lift_hover_i = int(record['lift_hover_waypoint_index'])
    lift_active = descent_active[::-1].copy()

    try:
        continuation_idx = _find_continuation_arm_motion(paths_orig, lift_idx, motion_type)
    except LookupError as exc:
        raise LookupError(
            f'[patch_motion_for_fixture_correction] continuation lookup failed for part '
            f'{part_id} ({motion_type} arm): {exc}') from exc
    continuation_active = np.asarray(paths_orig[continuation_idx][2][0], dtype=float)
    close_ratio = float(paths[int(record['close_motion_index'])][2])

    remainder = original_lift[lift_hover_i:]
    # gripper_to_part: the fixed gripper<-part transform implied by a rigid grasp, so that
    # part_pose(t) = gripper_fk_pose(t) @ gripper_to_part at any point along the path -- derived
    # from the SAME (grasp, final_pose) relationship get_pickup_gripper_pose uses to go the other
    # way (part pose -> gripper pose): gripper_pose = part_pose @ inv(gripper_to_part).
    gripper_final_pose = get_transform_matrix_quat(grasp.pos, grasp.quat)
    gripper_to_part = np.linalg.inv(gripper_final_pose) @ part_final_pose[part_id]
    part_hull_local_xy = _mesh_convex_hull_xy(os.path.join(assembly_dir, f'{part_id}.obj'))
    # The fixture's own footprint, rotated/translated by the SAME correction the fixture itself
    # moved by -- its footprint in the CORRECTED frame, i.e. the "new fixture surface" -- so it
    # can be compared directly against the actually-resolved (also corrected) part pose below,
    # rather than comparing nominal-vs-nominal and relying on a rigid-transform invariance
    # argument. (See _transform_lift_remainder docstring.)
    fixture_hull_xy_corrected = _transform_hull_xy_se2(fixture_hull_xy, dx_cm, dy_cm, dyaw)
    transformed_prefix, fixture_clear_i = _transform_lift_remainder(
        motion_planner, arm_chain, remainder, dx_cm, dy_cm, dyaw,
        corrected_hover_q_full, part_id=part_id, motion_type=motion_type,
        gripper_to_part=gripper_to_part, part_hull_local_xy=part_hull_local_xy,
        fixture_hull_xy_corrected=fixture_hull_xy_corrected, margin_cm=FIXTURE_CLEAR_MARGIN_CM)

    if fixture_clear_i is None:
        # The whole recorded lift/departure remainder stays over the fixture footprint (within
        # FIXTURE_CLEAR_MARGIN_CM) -- no untransformed nominal tail to fall back onto, so keep
        # transforming/re-solving every point (already done above) and reconnect with the
        # RRT-Connect+STOMP blend, same as before this fixture-aware path existed.
        seam_bridge = _bridge_lift_seam(
            motion_planner, arm_chain, lift_active[-1], transformed_prefix[1],
            part_id=part_id, motion_type=motion_type)
        t_lift_transform = time.time()
        continuation_q_full = arm_chain.active_to_full(continuation_active)
        transformed_last_full = arm_chain.active_to_full(transformed_prefix[-1])
        blend_active = _blend_lift_to_continuation(
            motion_planner, arm_chain, transformed_last_full, continuation_q_full, close_ratio,
            seed=seed, target_idx=target_idx, part_id=part_id, motion_type=motion_type)
        corrected_lift = np.vstack([
            lift_active, seam_bridge, transformed_prefix[1:], blend_active[1:]])
        fixture_exit_bridge = np.empty((0, transformed_prefix.shape[1]))
        blend_waypoint_count = len(blend_active)
    else:
        # transformed_prefix (== remainder[:fixture_clear_i+1], transformed/re-solved above) is
        # the near-fixture portion -- it's still near enough the fixture that its own recorded
        # nominal clearance can't be trusted after a correction. remainder[fixture_clear_i+1:] is
        # spliced in COMPLETELY UNCHANGED: it's the exact, offline full-scene-collision-checked
        # nominal path -- not re-transformed, not re-solved, not RRT-replanned.
        # Prefer a dense, checked joint-space chord once the part has cleared the fixture.  This
        # reconnects the corrected and nominal null-space postures directly; a Cartesian bridge
        # can keep the TCP smooth while still ending on a different IK branch from the copied
        # nominal tail.  If the chord self-collides, retain the established empty-scene
        # RRT/STOMP reconnect as the conservative fallback.
        seam_bridge = _bridge_lift_seam(
            motion_planner, arm_chain, lift_active[-1], transformed_prefix[1],
            part_id=part_id, motion_type=motion_type)
        direct_reconnect = _direct_lift_reconnect(
            motion_planner, arm_chain, transformed_prefix[-1],
            remainder[fixture_clear_i + 1], close_ratio)
        t_lift_transform = time.time()
        untransformed_tail = remainder[fixture_clear_i + 1:]
        if direct_reconnect is not None:
            fixture_exit_bridge = direct_reconnect[1:]
            corrected_lift = np.vstack([
                lift_active, seam_bridge, transformed_prefix[1:], fixture_exit_bridge,
                untransformed_tail[1:]])
            fixture_exit_reconnect = 'direct_joint'
        else:
            fixture_exit_bridge = _bridge_lift_seam(
                motion_planner, arm_chain, transformed_prefix[-1], remainder[fixture_clear_i + 1],
                part_id=part_id, motion_type=motion_type)
            corrected_lift = np.vstack([
                lift_active, seam_bridge, transformed_prefix[1:], fixture_exit_bridge,
                untransformed_tail])
            fixture_exit_reconnect = 'cartesian_bridge'
        blend_waypoint_count = 0

    if not np.array_equal(corrected_lift[-1], continuation_active):
        raise RuntimeError(
            '[patch_motion_for_fixture_correction] corrected lift path did not end exactly at '
            f'continuation motion[{continuation_idx}] waypoint 0'
            + ('' if fixture_clear_i is None else
               ' -- the untransformed nominal tail may not actually reconnect to the recorded '
               'continuation waypoint; check motion.pkl segment boundaries'))
    _check_collision(
        motion_planner, corrected_lift, close_ratio,
        part_id=part_id, motion_type=motion_type, label='corrected lift/departure')
    t_blend = time.time()

    hover_fk_error = float(np.linalg.norm(
        corrected_hover_pose_fk[:3, 3] - corrected_hover_target[:3, 3]))
    grasp_fk_error = float(np.linalg.norm(
        corrected_grasp_pose[:3, 3] - desired_grasp_pos))
    grasp_rotation_error = float(
        1.0 - np.trace(corrected_grasp_pose[:3, :3].T @ desired_grasp_ori) / 3.0)
    report_entry = {
        'actor': motion_type,
        'part_id': str(part_id),
        'approach_motion_index': target_idx,
        'close_motion_index': int(record['close_motion_index']),
        'lift_motion_index': lift_idx,
        'source_hover_waypoint_index': hover_i,
        'corrected_hover_waypoint_index': len(incoming_prefix) - 1,
        'corrected_grasp_waypoint_index': len(corrected_approach) - 1,
        'corrected_lift_hover_waypoint_index': len(lift_active) - 1,
        'hover_height_cm': HOVER_HEIGHT_CM,
        'hover_position_cm': corrected_hover_pose_fk[:3, 3].tolist(),
        'grasp_position_cm': corrected_grasp_pose[:3, 3].tolist(),
        'hover_fk_error_cm': hover_fk_error,
        'grasp_fk_error_cm': grasp_fk_error,
        'grasp_rotation_error_metric': grasp_rotation_error,
        'approach_descent_continuity_rad': float(np.max(np.abs(
            incoming_prefix[-1] - descent_active[0]))),
        'descent_lift_continuity_rad': float(np.max(np.abs(
            descent_active[-1] - lift_active[0]))),
        'lift_departure_continuity_rad': float(np.max(np.abs(
            lift_active[-1] - transformed_prefix[0]))),
        'lift_seam_gap_cm': float(np.linalg.norm(
            arm_chain.forward_kinematics(arm_chain.active_to_full(transformed_prefix[1]))[:3, 3]
            - arm_chain.forward_kinematics(arm_chain.active_to_full(lift_active[-1]))[:3, 3])),
        'lift_seam_bridge_waypoint_count': len(seam_bridge),
        'lift_continuation_continuity_rad': float(np.max(np.abs(
            corrected_lift[-1] - continuation_active))),
        'descent_waypoint_count': len(descent_active),
        'lift_transform_waypoint_count': len(transformed_prefix),
        'blend_waypoint_count': blend_waypoint_count,
        'fixture_clear_waypoint_index': fixture_clear_i,
        'fixture_exit_bridge_waypoint_count': len(fixture_exit_bridge),
        'fixture_exit_reconnect': fixture_exit_reconnect if fixture_clear_i is not None else None,
        'used_untransformed_nominal_tail': fixture_clear_i is not None,
        'continuation_motion_index': continuation_idx,
        'validation': 'passed',
    }
    timing = {
        'ik_s': t_ik - t_start,
        'hover_s': t_hover - t_ik,
        'descent_s': t_descent - t_hover,
        'lift_transform_s': t_lift_transform - t_descent,
        'blend_s': t_blend - t_lift_transform,
        'total_s': t_blend - t_start,
    }
    print(
        f'[patch] {motion_type} part {part_id}: correction complete at 5 cm hover; '
        f'descent {len(descent_active)} points; lift motion[{lift_idx}] continuous; '
        f"total={timing['total_s']:.1f}s (ik={timing['ik_s']:.1f} hover={timing['hover_s']:.1f} "
        f"descent={timing['descent_s']:.1f} lift_transform={timing['lift_transform_s']:.1f} "
        f"blend={timing['blend_s']:.1f})")

    return {
        'target_idx': target_idx,
        'motion_type': motion_type,
        'lift_idx': lift_idx,
        'corrected_approach': corrected_approach,
        'corrected_lift': corrected_lift,
        'report_entry': report_entry,
        'timing': timing,
    }


def _reassemble_results(targets, results, paths):
    """Apply each pickup's corrected paths to the shared `paths` list, in `targets` order
    (hold first, then move pickups in original sequence order) regardless of the order results
    were computed in -- so `correction_report.json` entry order and the deterministic (IK/pose)
    fields within each entry are reproducible across serial and parallel runs. The exact
    `corrected_lift` waypoints are NOT guaranteed byte-identical run-to-run -- see the
    reproducibility note on `_patch_single_pickup`. Must be called from a single thread; `paths`
    is not safe to mutate concurrently."""
    report_pickups = []
    for target_idx, *_ in targets:
        r = results[target_idx]
        paths[target_idx] = [
            r['motion_type'], 'arm', r['corrected_approach'].tolist(),
            paths[target_idx][3], paths[target_idx][4],
        ]
        lift_idx = r['lift_idx']
        paths[lift_idx] = [
            paths[lift_idx][0], 'arm', r['corrected_lift'].tolist(),
            paths[lift_idx][3], paths[lift_idx][4],
        ]
        report_pickups.append(r['report_entry'])
    return report_pickups


def _process_pickups_serial(targets, patch_kwargs):
    """Process every pickup sequentially on the calling thread, reusing whatever planner each
    target already carries (the existing shared hold/move planners are fine here -- there is
    only ever one thread touching them)."""
    results = {}
    for target_idx, motion_planner, arm_chain, ft_sensor, grasp, part_id in targets:
        results[target_idx] = _patch_single_pickup(
            target_idx, motion_planner, arm_chain, ft_sensor, grasp, part_id, **patch_kwargs)
    return results


_worker_planner = None  # set once per worker process by _worker_init
_worker_arm_chain = None


def _worker_init(arm_type, role, gripper_type, has_ft_sensor, arm_box):
    """Runs once in each freshly spawned worker process (ProcessPoolExecutor initializer).

    Builds this process's own arm_chain/ArmMotionPlanner -- neither is picklable (ikpy compiles
    FK/Jacobian via sympy.lambdify, producing closures that cannot cross a process boundary) and
    must never be constructed in the parent and passed in. See module docstring."""
    global _worker_planner, _worker_arm_chain
    _worker_arm_chain = get_arm_chain(arm_type, role)
    _worker_planner = ArmMotionPlanner(_worker_arm_chain, gripper_type, has_ft_sensor, arm_box)


def _patch_single_pickup_worker(target_idx, ft_sensor, grasp, part_id, patch_kwargs):
    """Process-pool task entry point: uses this worker's own planner/chain (set once by
    _worker_init) instead of receiving one -- `_patch_single_pickup` itself is unchanged and is
    shared with the serial path."""
    return _patch_single_pickup(
        target_idx, _worker_planner, _worker_arm_chain, ft_sensor, grasp, part_id, **patch_kwargs)


def _process_pickups_multiprocess(targets, patch_kwargs, arm_type, gripper_type,
                                  has_ft_sensor_move, arm_box_move, n_workers=None):
    """Process the hold pickup serially (in this process, using its own already-built planner --
    no need to pay pool startup for a single pickup), then the move pickups on worker
    *processes*.

    Each worker process builds its OWN arm_chain/ArmMotionPlanner via `_worker_init` rather than
    receiving one from this process: both are unpicklable (ikpy's sympy.lambdify closures), and
    ArmMotionPlanner additionally holds mutable trimesh.CollisionManager state that must not be
    touched from more than one worker at a time -- see the module docstring and
    docs/PARALLELIZATION_PLAN.md (Revision 2). Uses the 'spawn' context explicitly (not the
    platform-default 'fork' on Linux): forking after trimesh/fcl/sympy have already loaded
    native/compiled state is a known hazard class that spawn avoids by starting each worker from
    a clean interpreter.
    """
    hold_idx, hold_planner, hold_chain, hold_ft, hold_grasp, hold_part = targets[0]
    results = {
        hold_idx: _patch_single_pickup(
            hold_idx, hold_planner, hold_chain, hold_ft, hold_grasp, hold_part, **patch_kwargs)
    }

    move_targets = targets[1:]
    if not move_targets:
        return results
    if n_workers is None or n_workers <= 0:
        n_workers = len(move_targets)
    n_workers = min(n_workers, len(move_targets))

    ctx = multiprocessing.get_context('spawn')
    with ProcessPoolExecutor(
        max_workers=n_workers, mp_context=ctx,
        initializer=_worker_init,
        initargs=(arm_type, 'move', gripper_type, has_ft_sensor_move, arm_box_move),
    ) as executor:
        futures = {
            executor.submit(
                _patch_single_pickup_worker, target_idx, ft_sensor, grasp, part_id, patch_kwargs
            ): target_idx
            for target_idx, _, _, ft_sensor, grasp, part_id in move_targets
        }
        try:
            for future in as_completed(futures):
                results[futures[future]] = future.result()
        except BaseException:
            executor.shutdown(cancel_futures=True)  # drops not-yet-started tasks
            raise

    move_stage_totals = {}
    for target_idx, _, _, _, _, part_id in move_targets:
        for stage, seconds in results[target_idx]['timing'].items():
            move_stage_totals[stage] = move_stage_totals.get(stage, 0.0) + seconds
    print('[patch] === per-stage CPU-seconds summed across move pickups '
          f'({len(move_targets)} pickups, {n_workers} worker processes) ===')
    for stage, total_s in move_stage_totals.items():
        print(f'[patch]   {stage}: {total_s:.1f}s summed')
    return results


def _use_parallel(args):
    """FABRICA_FORCE_SERIAL=1 is an emergency override: ignores the default parallel path so a
    production run can be forced back to the known-good serial path without a code change."""
    if os.environ.get('FABRICA_FORCE_SERIAL') == '1':
        return False
    return bool(args.parallel)


def discover_corrected_pickup_candidates(log_dir, assembly_dir, correction_path,
                                         seed=None, optimized=None, only_key=None):
    """Build ranked corrected-grasp candidates without writing a plan or commanding ROS.

    The returned records intentionally contain only immutable plan inputs plus the ranked
    joint goals.  `review_fixture_pickup_ik` adds MoveIt plan-only paths and obtains the
    operator's selection; the patcher independently revalidates that selection later.
    """
    try:
        with open(correction_path, 'r', encoding='utf-8') as fp:
            correction = json.load(fp)
    except json.JSONDecodeError as exc:
        size = os.path.getsize(correction_path) if os.path.exists(correction_path) else 0
        raise RuntimeError(
            f'[review_fixture_pickup_ik] correction file is not valid JSON ({size} bytes): '
            f'{correction_path}. Re-run 03_corrected_plan.sh through its combine step, or pass '
            'a preserved fixture_pose_correction*.json from the same scan.') from exc
    dx_m, dy_m, dyaw = correction['dx_m'], correction['dy_m'], correction['dyaw_rad']
    if hypot(dx_m, dy_m) > MAX_TRANSLATION_M or abs(dyaw) > MAX_YAW_RAD:
        raise RuntimeError('fixture correction exceeds patcher bounds')
    dx_cm, dy_cm, dyaw = world_delta_to_board_delta(dx_m, dy_m, dyaw)
    with open(os.path.join(log_dir, 'precedence.pkl'), 'rb') as fp:
        precedence = pickle.load(fp)
    with open(os.path.join(log_dir, 'grasps.pkl'), 'rb') as fp:
        grasps = pickle.load(fp)
    gripper_type, arm_type, has_ft_sensor = grasps['gripper'], grasps['arm'], grasps['ft_sensor']
    if optimized is None:
        optimized = os.path.exists(os.path.join(log_dir, 'tree_opt.pkl'))
    if seed is None:
        with open(os.path.join(log_dir, 'stats.json'), 'r', encoding='utf-8') as fp:
            stats = json.load(fp)
        seed = stats['motion_plan_attempts'][-1]['seed']
    sequence, grasps_sequence = _reconstruct_sequence(log_dir, assembly_dir, precedence, grasps,
                                                        seed, optimized)
    with open(os.path.join(log_dir, 'fixture', 'pickup.json'), 'r', encoding='utf-8') as fp:
        pickup_nominal = json.load(fp)
    pickup_corrected = {part_id: get_transform_matrix(_apply_board_delta(entry, dx_cm, dy_cm, dyaw))
                        for part_id, entry in pickup_nominal.items()}
    part_pos_final, part_quat_final = load_pos_quat_dict(assembly_dir, transform='final')
    part_pos_final = {k: v + get_assembly_center(arm_type) for k, v in part_pos_final.items()}
    part_final = {part_id: get_transform_matrix_quat(part_pos_final[part_id], part_quat_final[part_id])
                  for part_id in part_pos_final}
    arm_chain_move, arm_chain_hold = get_arm_chain(arm_type, 'move'), get_arm_chain(arm_type, 'hold')
    arm_box_move, arm_box_hold = get_dual_arm_box(arm_type)
    planner_move = ArmMotionPlanner(arm_chain_move, gripper_type, has_ft_sensor['move'], arm_box_move)
    planner_hold = ArmMotionPlanner(arm_chain_hold, gripper_type, has_ft_sensor['hold'], arm_box_hold)
    with open(os.path.join(log_dir, 'motion.pkl'), 'rb') as fp:
        paths = pickle.load(fp)
    targets = [(_find_hold_pickup_index(paths), planner_hold, arm_chain_hold,
                has_ft_sensor['hold'], grasps_sequence[0][1], sequence[0][1])]
    for step, idx in enumerate(_find_move_pickup_indices(paths)):
        targets.append((idx, planner_move, arm_chain_move, has_ft_sensor['move'],
                        grasps_sequence[step][0][0], sequence[step][0]))
    records = []
    n_targets = len(targets)
    for target_i, (idx, planner, chain, ft_sensor, grasp, part_id) in enumerate(targets, start=1):
        role = paths[idx][0]
        if only_key is not None and f'{role}:{part_id}' != only_key:
            continue
        progress_label = f'{role}:{part_id} (pickup {target_i}/{n_targets}) '
        print(f'[review] discovering IK candidates for {role}:{part_id} (pickup {target_i}/{n_targets}) '
              '(nominal continuation + 80 general bounded starts)')
        nominal_q = np.asarray(paths[idx][2][-1], dtype=float)
        nominal_full = chain.active_to_full(nominal_q)
        nominal_target_pos, nominal_target_ori = _corrected_pickup_ik_target(
            planner, grasp, get_transform_matrix(pickup_nominal[part_id]),
            part_final[part_id], ft_sensor)
        corrected_target_pos, corrected_target_ori = _corrected_pickup_ik_target(
            planner, grasp, pickup_corrected[part_id], part_final[part_id], ft_sensor)
        print('[review]   nominal target  pos_cm={} euler_xyz_deg={}'.format(
            np.round(nominal_target_pos, 4).tolist(),
            np.round(Rotation.from_matrix(nominal_target_ori).as_euler('xyz', degrees=True), 4).tolist()))
        print('[review]   corrected target pos_cm={} euler_xyz_deg={}'.format(
            np.round(corrected_target_pos, 4).tolist(),
            np.round(Rotation.from_matrix(corrected_target_ori).as_euler('xyz', degrees=True), 4).tolist()))
        candidates = pickup_ik_candidates(planner, chain, grasp, pickup_corrected[part_id],
                                           part_final[part_id], nominal_full, ft_sensor,
                                           nominal_pickup_pose=get_transform_matrix(pickup_nominal[part_id]),
                                           progress_label=progress_label)
        records.append({
            'key': f'{role}:{part_id}', 'role': role, 'part_id': str(part_id),
            'approach_motion_index': idx, 'nominal_q_active': nominal_q.tolist(),
            'other_arm_q_active': _other_arm_state_before(paths, idx, role).tolist(),
            'candidates': [asdict(c) for c in candidates],
        })
    return {'schema_version': 1,
            'source_motion_sha256': motion_sha256(os.path.join(log_dir, 'motion.pkl')),
            'log_dir': os.path.abspath(log_dir),
            'correction_path': os.path.abspath(correction_path),
            'pickups': records}


def _reconstruct_sequence(log_dir, assembly_dir, precedence, grasps, seed, optimized):
    tree_path = os.path.join(log_dir, 'tree_opt.pkl' if optimized else 'tree.pkl')
    with open(tree_path, 'rb') as fp:
        tree = pickle.load(fp)
    if optimized:
        sequence, grasps_sequence = SequenceOptimizer(precedence, grasps).get_sequence(tree)
    else:
        asset_folder = os.path.join(project_base_dir, 'assets')
        planner = SequencePlanner(asset_folder, assembly_dir, precedence, grasps, save_sdf=True, contact_eps=None)
        sequence, grasps_sequence = planner.sample_sequence(tree, seed=seed)
    if sequence is None or grasps_sequence is None:
        raise RuntimeError(f'[patch_motion_for_fixture_correction] no feasible sequence found in {tree_path}')
    return sequence[::-1], grasps_sequence[::-1]  # forward-assembly order, matches run_motion_plan.py


def _load_approved_candidates(path, source_motion_path):
    """Load human selections written by the plan-only MoveIt reviewer."""
    if path is None:
        return {}
    with open(path, 'r', encoding='utf-8') as fp:
        data = json.load(fp)
    if data.get('schema_version') != 1:
        raise RuntimeError(f'[patch_motion_for_fixture_correction] unsupported review file: {path}')
    actual_hash = motion_sha256(source_motion_path)
    if data.get('source_motion_sha256') != actual_hash:
        raise RuntimeError('[patch_motion_for_fixture_correction] review file was made for a '
                           'different motion.pkl; refusing stale IK selections')
    selections = data.get('approved_candidates', {})
    if not isinstance(selections, dict):
        raise RuntimeError('[patch_motion_for_fixture_correction] review file has invalid approved_candidates')
    return selections


def patch_motion_for_fixture_correction(log_dir, assembly_dir, correction_path, out_dir,
                                        seed=None, optimized=None, approved_candidates_path=None,
                                        parallel=True, n_workers=None):
    if os.path.abspath(log_dir) == os.path.abspath(out_dir):
        raise ValueError('--out-dir must differ from --log-dir')
    if os.path.isdir(out_dir) and os.listdir(out_dir):
        raise FileExistsError(f'{out_dir} is not empty; choose a new scratch directory')

    with open(correction_path, 'r') as fp:
        correction = json.load(fp)
    dx_m, dy_m, dyaw = correction['dx_m'], correction['dy_m'], correction['dyaw_rad']
    if hypot(dx_m, dy_m) > MAX_TRANSLATION_M or abs(dyaw) > MAX_YAW_RAD:
        raise RuntimeError(
            f'[patch_motion_for_fixture_correction] correction ({dx_m:.3f}, {dy_m:.3f}) m, '
            f'{degrees(dyaw):.1f} deg exceeds the small-deviation bound '
            f'({MAX_TRANSLATION_M} m planar / {degrees(MAX_YAW_RAD):.0f} deg yaw) -- refusing to '
            f'patch rather than trust an IK/collision solve this far from the offline plan'
        )
    dx_cm, dy_cm, dyaw = world_delta_to_board_delta(dx_m, dy_m, dyaw)

    with open(os.path.join(log_dir, 'precedence.pkl'), 'rb') as fp:
        precedence = pickle.load(fp)
    with open(os.path.join(log_dir, 'grasps.pkl'), 'rb') as fp:
        grasps = pickle.load(fp)
    gripper_type, arm_type, has_ft_sensor = grasps['gripper'], grasps['arm'], grasps['ft_sensor']

    if optimized is None:
        optimized = os.path.exists(os.path.join(log_dir, 'tree_opt.pkl'))
    if seed is None:
        with open(os.path.join(log_dir, 'stats.json'), 'r') as fp:
            stats = json.load(fp)
        try:
            seed = stats['motion_plan_attempts'][-1]['seed']
        except (KeyError, IndexError) as exc:
            raise RuntimeError(
                f'[patch_motion_for_fixture_correction] could not read a seed from '
                f'{log_dir}/stats.json (no motion_plan_attempts); pass --seed explicitly'
            ) from exc

    sequence, grasps_sequence = _reconstruct_sequence(log_dir, assembly_dir, precedence, grasps, seed, optimized)

    pickup_path = os.path.join(log_dir, 'fixture', 'pickup.json')
    with open(pickup_path, 'r') as fp:
        pickup_pose_nominal = json.load(fp)
    pickup_pose_corrected = {
        part_id: get_transform_matrix(_apply_board_delta(entry, dx_cm, dy_cm, dyaw))
        for part_id, entry in pickup_pose_nominal.items()
    }

    part_pos_final, part_quat_final = load_pos_quat_dict(assembly_dir, transform='final')
    part_pos_final = {k: v + get_assembly_center(arm_type) for k, v in part_pos_final.items()}
    part_final_pose = {
        part_id: get_transform_matrix_quat(part_pos_final[part_id], part_quat_final[part_id])
        for part_id in part_pos_final
    }

    arm_chain_move, arm_chain_hold = get_arm_chain(arm_type, 'move'), get_arm_chain(arm_type, 'hold')
    arm_box_move, arm_box_hold = get_dual_arm_box(arm_type)
    motion_planner_move = ArmMotionPlanner(arm_chain_move, gripper_type, has_ft_sensor['move'], arm_box_move)
    motion_planner_hold = ArmMotionPlanner(arm_chain_hold, gripper_type, has_ft_sensor['hold'], arm_box_hold)

    with open(os.path.join(log_dir, 'motion.pkl'), 'rb') as fp:
        paths_orig = pickle.load(fp)
    approved_candidates = _load_approved_candidates(
        approved_candidates_path, os.path.join(log_dir, 'motion.pkl'))
    paths = [list(entry) for entry in paths_orig]  # per-entry shallow copy; only targets mutate
    semantics, semantics_source = load_and_validate_semantics(
        log_dir, paths,
        os.path.join(project_base_dir, 'planning', 'legacy_fixture_boundaries'))
    records_by_approach = {
        int(record['approach_motion_index']): record for record in semantics['pickups']
    }

    part_hold = sequence[0][1]
    grasp_hold = grasps_sequence[0][1]
    hold_idx = _find_hold_pickup_index(paths)
    move_indices = _find_move_pickup_indices(paths)
    if len(move_indices) != len(sequence):
        raise RuntimeError(
            f'[patch_motion_for_fixture_correction] found {len(move_indices)} move pickup '
            f'switch groups in motion.pkl but the reconstructed sequence has {len(sequence)} '
            f'steps -- refusing to guess a correspondence'
        )

    targets = [(hold_idx, motion_planner_hold, arm_chain_hold, has_ft_sensor['hold'], grasp_hold, part_hold)]
    for step, move_idx in enumerate(move_indices):
        part_move = sequence[step][0]
        grasp_move = grasps_sequence[step][0][0]
        targets.append((move_idx, motion_planner_move, arm_chain_move, has_ft_sensor['move'], grasp_move, part_move))

    fixture_hull_xy = _mesh_convex_hull_xy(
        os.path.join(log_dir, FIXTURE_MESH_RELATIVE_PATH), scale_to_cm=FIXTURE_MESH_SCALE_TO_CM)
    patch_kwargs = dict(
        paths=paths, paths_orig=paths_orig, records_by_approach=records_by_approach,
        pickup_pose_corrected=pickup_pose_corrected, part_final_pose=part_final_pose,
        approved_candidates=approved_candidates, dx_cm=dx_cm, dy_cm=dy_cm, dyaw=dyaw, seed=seed,
        assembly_dir=assembly_dir, fixture_hull_xy=fixture_hull_xy,
    )
    if parallel:
        t_process = time.time()
        results = _process_pickups_multiprocess(
            targets, patch_kwargs, arm_type, gripper_type, has_ft_sensor['move'], arm_box_move,
            n_workers=n_workers)
        print(f'[patch] parallel processing of {len(targets)} pickup(s) took '
              f'{time.time() - t_process:.1f}s')
    else:
        results = _process_pickups_serial(targets, patch_kwargs)
    report_pickups = _reassemble_results(targets, results, paths)

    os.makedirs(out_dir, exist_ok=True)
    corrected_motion_path = os.path.join(out_dir, 'motion.pkl')
    with open(corrected_motion_path, 'wb') as fp:
        pickle.dump(paths, fp)
    report = {
        'schema_version': 1,
        'status': 'validated',
        'source_motion_sha256': motion_sha256(os.path.join(log_dir, 'motion.pkl')),
        'corrected_motion_sha256': motion_sha256(corrected_motion_path),
        'semantics_source': os.path.abspath(semantics_source),
        'fixture_correction': {
            'dx_m': dx_m,
            'dy_m': dy_m,
            'dyaw_rad': dyaw,
        },
        'approved_candidates_path': (None if approved_candidates_path is None
                                     else os.path.abspath(approved_candidates_path)),
        'pickups': report_pickups,
    }
    with open(os.path.join(out_dir, 'correction_report.json'), 'w') as fp:
        json.dump(report, fp, indent=2)
        fp.write('\n')
    return out_dir


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--log-dir', type=str, required=True)
    parser.add_argument('--assembly-dir', type=str, required=True)
    parser.add_argument('--correction', type=str, required=True,
                        help='fixture_pose_correction.json path (world-frame dx_m/dy_m/dyaw_rad)')
    parser.add_argument('--out-dir', type=str, required=True)
    parser.add_argument('--seed', type=int, default=None,
                        help='override the seed auto-read from --log-dir/stats.json')
    parser.add_argument('--optimized', choices=['auto', 'on', 'off'], default='auto',
                        help='auto = detect from tree_opt.pkl presence in --log-dir (default)')
    parser.add_argument('--approved-candidates', default=None,
                        help='JSON selections emitted by planning.tools.review_fixture_pickup_ik')
    parser.add_argument('--parallel', dest='parallel', action='store_true', default=True,
                        help='process move pickups on worker processes (the default).')
    parser.add_argument('--serial', dest='parallel', action='store_false',
                        help='process pickups serially; FABRICA_FORCE_SERIAL=1 also forces this mode.')
    parser.add_argument('--n-workers', type=int, default=None,
                        help='worker process count for parallel mode (default: one per move pickup)')
    args = parser.parse_args()
    optimized = {'auto': None, 'on': True, 'off': False}[args.optimized]
    out_dir = patch_motion_for_fixture_correction(
        args.log_dir, args.assembly_dir, args.correction, args.out_dir,
        seed=args.seed, optimized=optimized, approved_candidates_path=args.approved_candidates,
        parallel=_use_parallel(args), n_workers=args.n_workers)
    print(out_dir)


if __name__ == '__main__':
    main()
