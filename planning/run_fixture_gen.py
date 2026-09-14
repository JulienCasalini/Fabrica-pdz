import os
os.environ['OMP_NUM_THREADS'] = '1'
import sys

project_base_dir = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
sys.path.append(project_base_dir)

import numpy as np
import pickle
from scipy.spatial.transform import Rotation as R
from scipy.spatial import Delaunay
from rectpack import newPacker
import trimesh
import json
from time import time

from assets.load import load_pos_quat_dict
from assets.transform import get_transform_matrix, get_transform_matrix_quat, mat_to_pos_quat, get_pos_euler_from_transform_matrix
from planning.robot.geometry import load_part_meshes, load_gripper_meshes, transform_gripper_meshes, get_buffered_meshes
from planning.robot.workcell import get_assembly_center, get_board_dx, get_fixture_min_y, get_fixture_blocking_size, require_support_bounds_on_table
from planning.run_seq_plan import SequencePlanner
from planning.run_seq_opt import SequenceOptimizer
from planning.config import OPEN_RATIO_REST, RETRACT_OPEN_RATIO
from planning.utils.fixture_countersunk import generate_countersunk_pad, generate_through_hole
from planning.utils.fixture_markers import add_aruco_markers_to_fixture, _section_polygon


# fixture board parameters
DX = get_board_dx()
BOTTOM_THICKNESS = 0.5 # bottom thickness of the fixture without mold
EDGE_THICKNESS = 3.0 # thickness of the fixture edge
MIN_MOLD_DEPTH = 1.0 # minimum depth of the mold
MOLD_EDGE_OFFSET_PART = [0.05, 0.05, 0.0] # offset from part edge to mold edge
MOLD_EDGE_OFFSET_GRIPPER = [0.8, 0.8, 0.4] # offset from gripper edge to mold edge (legacy)
# --markers aruco only: wider XY wall gap + an aggressively deeper vertical channel for the
# descending PDZ gripper to pass through at pickup. Swapped in for MOLD_EDGE_OFFSET_GRIPPER
# in run_fixture_gen so the legacy path (run_kuka_pdz8_targets.sh) is byte-for-byte unchanged.
MOLD_EDGE_OFFSET_GRIPPER_ARUCO = [1.2, 1.2, 2.5]
PART_BOUNDARY_OFFSET = 0.2 # offset from part boundary to part edge
PART_GAP = 3.0 # gap between parts (adjusted per gripper in run_fixture_gen). Kept at 2.0:
               # the KUKA/PDZ plumbers_block fixture must stay within FIXTURE_MAX_FOOTPRINT
               # and a wider gap rounds the packed board past the 25 x 20 cm cap.
MAX_BIN_SIZE_SINGLE = [12 * DX, 10 * DX] # maximum size of bin for rect pack (one print). X
                                          # matches MAX_BIN_SIZE_BLOCKING / the 30 cm KUKA
                                          # fixture cap so the packer can trade Y depth for X
                                          # width instead of being forced into a tall layout.
MAX_BIN_SIZE_DOUBLE = [12 * DX, 20 * DX] # maximum size of bin for rect pack (two prints)
MAX_BIN_SIZE_BLOCKING = [12 * DX, 20 * DX] # maximum size of bin for rect pack (blocking collision check)
DELTA_BIN_SIZE = 1 * DX # delta size of bin for rect pack
DELTA_BUFFER_SIZE = 2.0 # delta size of buffer for part-gripper collision

# default hard footprint cap for the KUKA/PDZ ArUco fixture (cm), overridable with
# --marker-max-footprint. The -X/+X slab rim is widened up to this cap so the ArUco
# markers have a bare perimeter strip; regeneration raises if the packed board still
# exceeds it. [25, 20] is the plumbers_block value (keeps that fixture byte-identical);
# a busier assembly (cooling_manifold) needs the full [30, 30] KUKA envelope.
FIXTURE_MAX_FOOTPRINT = np.array([25.0, 20.0])
# plain 8 mm mounting-screw holes drilled straight through the solid bottom slab
SCREW_PITCH = 5.0            # hole-to-hole grid spacing, cm
SCREW_HOLE_DIAMETER = 0.8    # plain through-bore, cm (8 mm)
HOLE_EDGE_INSET = 1.1        # keep a drilled hole centre this far in from the slab edge, cm
HOLE_ISLAND_CLR = 0.5        # ... and this far from a carved pocket, cm (5 mm clear of the
                             # 8 mm bore's rim -> 9 mm centre-to-pocket; M16-head screws)
HOLE_MARKER_CLR = 0.7        # ... and this far from an ArUco marker tile, cm
MARKERS_MIN = 2              # regeneration fails if fewer ArUco markers than this are placed
MARKERS_MAX = 6             # fixture_markers caps placement here; kept for the sanity check below


def generate_individual_pose_info(part_cfg_final, sequence, grasps_sequence):
    
    part_meshes_final = part_cfg_final['mesh']
    pose_info = {}
    sequence_forward = sequence[::-1]
    grasps_sequence_forward = grasps_sequence[::-1]

    for i, ((part_move, part_hold), (grasps_move, grasp_hold)) in enumerate(zip(sequence_forward, grasps_sequence_forward)):
        grasp_move_final = grasps_move[0]

        if i == 0: # first step, both arm pick up
            gripper_l2r_dir = R.from_quat(grasp_hold.quat[[1, 2, 3, 0]]).apply([0, -1, 0])
            gripper_b2f_dir = R.from_quat(grasp_hold.quat[[1, 2, 3, 0]]).apply([0, 0, 1])
            target_l2r_dir = np.array([1, 0, 0])
            target_b2f_dir = np.array([0, 0, -1])
            pickup_rot_mat = R.align_vectors([target_l2r_dir, target_b2f_dir], [gripper_l2r_dir, gripper_b2f_dir])[0].as_matrix()

            hold_mesh = part_meshes_final[part_hold].copy()
            pickup_transform_mat = np.eye(4)
            pickup_transform_mat[:3, :3] = pickup_rot_mat
            hold_mesh.apply_transform(pickup_transform_mat)

            pose_info[part_hold] = {
                'extent_x': hold_mesh.extents[0], 
                'extent_y': hold_mesh.extents[1], 
                'center_x': np.min(hold_mesh.vertices[:, 0]) + hold_mesh.extents[0] / 2,
                'center_y': np.min(hold_mesh.vertices[:, 1]) + hold_mesh.extents[1] / 2,
                'min_z': np.min(hold_mesh.vertices[:, 2]),
                'rot_mat': pickup_rot_mat,
            }
        
        # move arm pick up
        gripper_l2r_dir = R.from_quat(grasp_move_final.quat[[1, 2, 3, 0]]).apply([0, -1, 0])
        gripper_b2f_dir = R.from_quat(grasp_move_final.quat[[1, 2, 3, 0]]).apply([0, 0, 1])
        target_l2r_dir = np.array([1, 0, 0])
        target_b2f_dir = np.array([0, 0, -1])
        pickup_rot_mat = R.align_vectors([target_l2r_dir, target_b2f_dir], [gripper_l2r_dir, gripper_b2f_dir])[0].as_matrix()

        move_mesh = part_meshes_final[part_move].copy()
        pickup_transform_mat = np.eye(4)
        pickup_transform_mat[:3, :3] = pickup_rot_mat
        move_mesh.apply_transform(pickup_transform_mat)

        pose_info[part_move] = {
            'extent_x': move_mesh.extents[0], 
            'extent_y': move_mesh.extents[1], 
            'center_x': np.min(move_mesh.vertices[:, 0]) + move_mesh.extents[0] / 2,
            'center_y': np.min(move_mesh.vertices[:, 1]) + move_mesh.extents[1] / 2,
            'min_z': np.min(move_mesh.vertices[:, 2]),
            'rot_mat': pickup_rot_mat,
        }

    return pose_info


def plot_packing(packer):
    import matplotlib.pyplot as plt
    import matplotlib.patches as patches

    for index, abin in enumerate(packer):
        bw, bh  = abin.width, abin.height

        fig = plt.figure()
        ax = fig.add_subplot(111, aspect='equal')
        for rect in abin:
            x, y, w, h = rect.x, rect.y, rect.width, rect.height
            plt.axis([0,bw,0,bh])
            # print('rectangle', w,h)
            patch = patches.Rectangle(
                                        (x, y),  # (x,y)
                                        w,          # width
                                        h,          # height
                                        facecolor="#00ffff",
                                        edgecolor="black",
                                        linewidth=3
                                    )
            ax.add_patch(patch)
            rx, ry = patch.get_xy()
            cx = rx + patch.get_width()/2.0
            cy = ry + patch.get_height()/2.0

            ax.annotate(f'w:{w}\nh:{h}', (cx, cy), color='b', weight='bold', 
                        fontsize=4, ha='center', va='center')
        
        plt.show()


def run_bin_packing(pose_info, bin_size, rotation=False):
    packer = newPacker(rotation=rotation)

    for part_id, part_pose_info in pose_info.items():
        packer.add_rect(part_pose_info['extent_x'] + PART_GAP, part_pose_info['extent_y'] + PART_GAP, part_id)
    packer.add_bin(bin_size[0], bin_size[1])

    packer.pack()
    all_rects = packer.rect_list()
    if len(all_rects) == len(pose_info):
        return packer
    else:
        return None


def generate_pickup_pose(pose_info, min_fixture_y, render=False):

    rotation = False
    packer = run_bin_packing(pose_info, MAX_BIN_SIZE_DOUBLE) # try big bin size
    if packer is None:
        # fall back to allowing 90-degree yaw rotations of parts at pickup: a yaw
        # rotation keeps the gripper approach vertical, so grasps stay valid; this
        # rescues parts whose footprint is longer than the bin width
        rotation = True
        packer = run_bin_packing(pose_info, MAX_BIN_SIZE_DOUBLE, rotation=True)
    if packer is None:
        return None, None # no feasible bin size

    packer = run_bin_packing(pose_info, MAX_BIN_SIZE_SINGLE, rotation=rotation) # try small bin size
    if packer is not None:
        max_bin_size = MAX_BIN_SIZE_SINGLE
    else:
        max_bin_size = MAX_BIN_SIZE_DOUBLE

    best_packer = packer
    best_bin_size = max_bin_size
    best_bin_area = np.prod(max_bin_size)

    delta_bin_size = DELTA_BIN_SIZE
    min_bin_area = np.sum([(pose_info[part_id]['extent_x'] + PART_GAP) * (pose_info[part_id]['extent_y'] + PART_GAP) for part_id in pose_info.keys()])
    min_bin_x = max(np.ceil(min_bin_area / max_bin_size[1] / delta_bin_size), 4) * delta_bin_size
    min_bin_y = max(np.ceil(min_bin_area / max_bin_size[0] / delta_bin_size), 4) * delta_bin_size

    for bin_x in np.arange(min_bin_x, max_bin_size[0] + 0.5 * delta_bin_size, delta_bin_size):
        for bin_y in np.arange(min_bin_y, max_bin_size[1] + 0.5 * delta_bin_size, delta_bin_size):
            current_area = bin_x * bin_y
            if current_area >= best_bin_area:
                continue

            packer = run_bin_packing(pose_info, [bin_x, bin_y], rotation=rotation)
            if packer is not None:
                best_packer = packer
                best_bin_size = [bin_x, bin_y]
                best_bin_area = current_area

    packer, bin_size = best_packer, best_bin_size

    if render:
        plot_packing(packer)

    pickup_pose = {}
    for rect in packer[0]:
        part_id = rect.rid
        extent_x, extent_y = pose_info[part_id]['extent_x'] + PART_GAP, pose_info[part_id]['extent_y'] + PART_GAP
        center_x, center_y = pose_info[part_id]['center_x'], pose_info[part_id]['center_y']
        rot_mat = pose_info[part_id]['rot_mat']
        # detect whether the packer rotated this rect by 90 degrees (only possible in
        # rotation fallback mode) and rotate the part pose about z accordingly
        if rotation and abs(rect.width - extent_x) > 1e-6 and abs(rect.width - extent_y) < 1e-6:
            rot_z90 = np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])
            rot_mat = rot_z90 @ rot_mat
            center_x, center_y = -center_y, center_x
        part_transform = np.eye(4)
        part_transform[:3, :3] = rot_mat
        part_transform[:3, 3] = np.array([
            rect.x + rect.width / 2 - center_x - bin_size[0] / 2,
            rect.y + rect.height / 2 - center_y + min_fixture_y,
            BOTTOM_THICKNESS - pose_info[part_id]['min_z']])
        pickup_pose[part_id] = get_pos_euler_from_transform_matrix(part_transform).tolist()

    return pickup_pose, bin_size


def get_swept_mesh(mesh_start, mesh_end):
    mesh_swept = trimesh.points.PointCloud(mesh_start.vertices.tolist() + mesh_end.vertices.tolist())
    mesh_swept = trimesh.convex.convex_hull(np.unique(mesh_swept.vertices.round(decimals=6), axis=0), qhull_options='Qx Qs Qt')
    return mesh_swept


def generate_pickup_meshes(part_cfg_final, sequence, grasps_sequence, gripper_type, pickup_pose):

    part_meshes_final = part_cfg_final['mesh']
    asset_folder = os.path.join(project_base_dir, 'assets')
    gripper_meshes = load_gripper_meshes(gripper_type, asset_folder)

    # pickup part meshes
    part_meshes_pickup = {k: v.copy() for k, v in part_meshes_final.items()}
    for part_id, part_transform in pickup_pose.items():
        part_meshes_pickup[part_id].apply_transform(get_transform_matrix(part_transform))
    
    # pickup gripper meshes
    sequence_forward = sequence[::-1]
    grasps_sequence_forward = grasps_sequence[::-1]
    gripper_meshes_pickup = {}

    for i, ((part_move, part_hold), (grasps_move_t, grasp_hold)) in enumerate(zip(sequence_forward, grasps_sequence_forward)):
        grasp_move_final = grasps_move_t[0]

        if i == 0:
            gripper_final_mat_hold = get_transform_matrix_quat(grasp_hold.pos, grasp_hold.quat)
            part_pickup_mat_hold = get_transform_matrix(pickup_pose[part_hold])
            gripper_pickup_mat_hold = part_pickup_mat_hold @ gripper_final_mat_hold
            gripper_hold_pickup_pos, gripper_hold_pickup_quat = mat_to_pos_quat(gripper_pickup_mat_hold)
            gripper_meshes_hold_tight = transform_gripper_meshes(gripper_type, gripper_meshes, gripper_hold_pickup_pos, gripper_hold_pickup_quat, np.eye(4), max(grasp_hold.open_ratio - 0.05, 0.0))
            hold_transport_open_ratio = max(
                OPEN_RATIO_REST,
                min(grasp_hold.open_ratio + RETRACT_OPEN_RATIO, 1.0),
            )
            gripper_meshes_hold_loose = transform_gripper_meshes(gripper_type, gripper_meshes, gripper_hold_pickup_pos, gripper_hold_pickup_quat, np.eye(4), hold_transport_open_ratio)
            gripper_meshes_pickup[part_hold] = trimesh.boolean.union([get_swept_mesh(gripper_meshes_hold_tight[gripper_part], gripper_meshes_hold_loose[gripper_part]) for gripper_part in gripper_meshes_hold_tight.keys()])

        gripper_final_mat_move = get_transform_matrix_quat(grasp_move_final.pos, grasp_move_final.quat)
        part_pickup_mat_move = get_transform_matrix(pickup_pose[part_move])
        gripper_pickup_mat_move = part_pickup_mat_move @ gripper_final_mat_move
        gripper_move_pickup_pos, gripper_move_pickup_quat = mat_to_pos_quat(gripper_pickup_mat_move)
        gripper_meshes_move_tight = transform_gripper_meshes(gripper_type, gripper_meshes, gripper_move_pickup_pos, gripper_move_pickup_quat, np.eye(4), max(grasp_move_final.open_ratio - 0.05, 0.0))
        move_transport_open_ratio = max(
            OPEN_RATIO_REST,
            min(grasp_move_final.open_ratio + RETRACT_OPEN_RATIO, 1.0),
        )
        gripper_meshes_move_loose = transform_gripper_meshes(gripper_type, gripper_meshes, gripper_move_pickup_pos, gripper_move_pickup_quat, np.eye(4), move_transport_open_ratio)
        gripper_meshes_pickup[part_move] = trimesh.boolean.union([get_swept_mesh(gripper_meshes_move_tight[gripper_part], gripper_meshes_move_loose[gripper_part]) for gripper_part in gripper_meshes_move_tight.keys()])

    return part_meshes_pickup, gripper_meshes_pickup


def generate_fixture(part_meshes_pickup, gripper_meshes_pickup, bin_size, min_fixture_y):

    # determine fixture height and part positions
    board_height_max = 0.0

    for part_id in part_meshes_pickup.keys():

        part_mesh = part_meshes_pickup[part_id]
        part_com = part_mesh.center_mass

        board_height = BOTTOM_THICKNESS + MIN_MOLD_DEPTH
        while True:
            part_sliced = part_mesh.slice_plane([0, 0, board_height], [0, 0, -1], cap=True)
            hole_hull = Delaunay(part_sliced.vertices[:, :2])
            if hole_hull.find_simplex(part_com[:2]) >= 0: # com inside hole hull
                break
            board_height += 1.0

        if board_height > board_height_max:
            board_height_max = board_height

    # verify bin size
    part_meshes_concat = trimesh.util.concatenate(list(part_meshes_pickup.values()))
    part_meshes_vertices_in_fixture = part_meshes_concat.vertices[part_meshes_concat.vertices[:, 2] < board_height_max]
    vertices_min, vertices_max = part_meshes_vertices_in_fixture.min(axis=0), part_meshes_vertices_in_fixture.max(axis=0)
    part_extent = vertices_max - vertices_min
    edge_gap = (np.array(bin_size) - part_extent[:2]) / 2
    assert np.all(edge_gap >= 0), 'Bin size is too small'

    # generate compact fixture mesh
    box_min, box_max = np.zeros(3), np.zeros(3)
    box_units = np.floor(part_extent[:2] / DX) + 1
    box_units = np.ceil(box_units / 2) * 2 # make it even
    box_extent = box_units * DX
    box_min = np.array([-box_extent[0] / 2, min_fixture_y, 0])
    box_max = np.array([box_extent[0] / 2, min_fixture_y + box_extent[1], board_height_max])
    board_mesh = trimesh.creation.box(bounds=[box_min, box_max])
    board_mesh_bottom = trimesh.creation.box(bounds=[box_min, [box_max[0], box_max[1], BOTTOM_THICKNESS]])

    # part translation
    box_center = (box_min + box_max) / 2.0
    part_center = (vertices_min + vertices_max) / 2.0
    part_translation = box_center - part_center
    part_translation[2] = 0.0

    # create convex hull for each part with swept volume
    part_meshes_swept = {}
    for part_id, part_mesh in part_meshes_pickup.items():
        part_mesh_swept_low = part_mesh.slice_plane([0, 0, board_height_max + 0.01], [0, 0, -1], cap=True)
        part_mesh_swept_high = part_mesh_swept_low.copy()
        part_mesh_swept_high.apply_translation([0, 0, board_height_max - BOTTOM_THICKNESS + 0.01])
        part_meshes_swept[part_id] = get_swept_mesh(part_mesh_swept_low, part_mesh_swept_high)

    # subtract parts from board, only keep part area
    part_boxes = []
    for part_id, part_mesh in part_meshes_swept.items():
        part_mesh_buffered = get_buffered_meshes(part_mesh, np.array(MOLD_EDGE_OFFSET_PART) / 2)
        part_mesh_buffered.apply_translation(part_translation)
        board_mesh = trimesh.boolean.difference([board_mesh, part_mesh_buffered])

        part_vertices = part_mesh_buffered.vertices
        part_min, part_max = part_vertices.min(axis=0), part_vertices.max(axis=0)
        part_min -= PART_BOUNDARY_OFFSET
        part_max += PART_BOUNDARY_OFFSET
        part_min[2] = 0.0 - 1e-2
        part_max[2] = part_meshes_pickup[part_id].center_mass[2] + 0.5
        part_box = trimesh.creation.box(bounds=[part_min, part_max])
        part_boxes.append(part_box)

        if gripper_meshes_pickup[part_id].vertices.min(axis=0)[2] < board_height_max:
            gripper_hull_pickup = gripper_meshes_pickup[part_id].slice_plane([0, 0, board_height_max + 0.01], [0, 0, -1], cap=True).convex_hull
            gripper_hull_pickup_buffered = get_buffered_meshes(gripper_hull_pickup, np.array(MOLD_EDGE_OFFSET_GRIPPER) / 2)
            gripper_hull_pickup_buffered.apply_translation(part_translation)
            board_mesh = trimesh.boolean.difference([board_mesh, gripper_hull_pickup_buffered])

    part_boxes = trimesh.boolean.union(part_boxes)
    board_mesh = trimesh.boolean.intersection([board_mesh, part_boxes])
    board_mesh = trimesh.boolean.union([board_mesh, board_mesh_bottom])

    return board_mesh, part_translation


def check_part_gripper_collision(part_meshes_pickup, gripper_meshes_pickup, sequence):

    part_disassembly_sequence = [part_move for part_move, _ in sequence] + [sequence[-1][1]]
    parts_to_buffer = []
    col_manager = trimesh.collision.CollisionManager()
    for part_id in part_disassembly_sequence:
        if col_manager.in_collision_single(gripper_meshes_pickup[part_id]):
            parts_to_buffer.append(part_id)
        col_manager.add_object(part_id, part_meshes_pickup[part_id])

    return parts_to_buffer


def add_countersunk_pads_to_fixture(fixture_mesh, min_fixture_y):
    bin_size = fixture_mesh.extents[:2]
    pad_lower_x, pad_upper_x = -bin_size[0] / 2 - DX / 2, bin_size[0] / 2 + DX / 2
    pad_lower_y, pad_upper_y = min_fixture_y + DX / 2, min(min_fixture_y + bin_size[1] - DX / 2, min_fixture_y + MAX_BIN_SIZE_DOUBLE[1] // 2 + DX / 2)
    pad_centers = [(pad_lower_x, pad_lower_y), (pad_upper_x, pad_lower_y), (pad_lower_x, pad_upper_y), (pad_upper_x, pad_upper_y)]
    pad_meshes = []
    for pad_center in pad_centers:
        pad_mesh = generate_countersunk_pad()
        pad_mesh.apply_translation([pad_center[0], pad_center[1], 0.0])
        pad_meshes.append(pad_mesh)
    fixture_mesh = trimesh.boolean.union([fixture_mesh] + pad_meshes)
    return fixture_mesh


def _slab_hole_lattice(bounds):
    """The SCREW_PITCH lattice of candidate hole centres, centred in the slab footprint and
    symmetric, with a half-pitch margin to the edges. Returns (xs, ys)."""
    (x_lo, y_lo), (x_hi, y_hi) = bounds[0][:2], bounds[1][:2]

    def ticks(lo, hi):
        n = int((hi - lo - SCREW_PITCH) // SCREW_PITCH) + 1
        start = 0.5 * (lo + hi) - 0.5 * (n - 1) * SCREW_PITCH
        return [start + k * SCREW_PITCH for k in range(max(n, 1))]

    return ticks(x_lo, x_hi), ticks(y_lo, y_hi)


def slab_hole_corners(fixture_mesh):
    """The four outer lattice points - the reliable clamp positions. Passed to the ArUco step
    as keep-outs before the marker rows are placed, and always drilled afterwards."""
    xs, ys = _slab_hole_lattice(fixture_mesh.bounds)
    return [(xs[0], ys[0]), (xs[-1], ys[0]), (xs[0], ys[-1]), (xs[-1], ys[-1])]


def plan_slab_screw_holes(fixture_mesh, markers_meta, slab_top_z):
    """Mounting-hole centres in the solid bottom slab, taken **only from the rim** of the
    SCREW_PITCH lattice - its outer ring (x at the first/last column, or y at the first/last
    row), never the interior grid points. Clamping load belongs at the slab edge; interior
    bolts mostly fought the mold pockets and ArUco tiles for space and rarely cleared.

    Each kept centre is HOLE_EDGE_INSET from the slab edge, HOLE_ISLAND_CLR from any carved
    pocket and HOLE_MARKER_CLR from any ArUco tile *including its printed white border*
    (``white_footprint_cm``). The four lattice corners are forced in; the rest of the ring is
    opportunistic."""
    from shapely.geometry import box as _box, Point
    from shapely.ops import unary_union

    slab = _section_polygon(fixture_mesh, slab_top_z - 0.10)
    island = _section_polygon(fixture_mesh, slab_top_z + 0.15)
    if slab is None:
        return []
    free = slab.buffer(-HOLE_EDGE_INSET)
    if island is not None:
        free = free.difference(island.buffer(HOLE_ISLAND_CLR))
    tiles = []
    for mk in (markers_meta or {}).get('markers', []):
        c = mk.get('white_footprint_cm') or mk['corners_cm']
        tiles.append(_box(min(p[0] for p in c), min(p[1] for p in c),
                          max(p[0] for p in c), max(p[1] for p in c)))
    if tiles:
        free = free.difference(unary_union(tiles).buffer(HOLE_MARKER_CLR))

    xs, ys = _slab_hole_lattice(fixture_mesh.bounds)
    corners = {(xs[0], ys[0]), (xs[-1], ys[0]), (xs[0], ys[-1]), (xs[-1], ys[-1])}
    rim = [(x, y) for x in xs for y in ys
           if x in (xs[0], xs[-1]) or y in (ys[0], ys[-1])]
    r = SCREW_HOLE_DIAMETER / 2.0
    keep = []
    for x, y in rim:
        if (x, y) in corners or free.contains(Point(x, y).buffer(r)):
            keep.append((x, y))
    return keep


def drill_slab_screw_holes(fixture_mesh, body_mesh, centers, inlay_meshes=(), verbose=True):
    """Drill plain SCREW_HOLE_DIAMETER through-bores at ``centers`` into the fixture, the body
    **and every inlay mesh** (white / black). Drilling the inlays too keeps the
    body + white + black volume split exact even when a forced clamp-corner hole grazes a
    marker pocket on a very tight board. Envelope unchanged.

    Returns ``(fixture_out, body_out, inlay_outs)`` where ``inlay_outs`` is a list aligned
    with ``inlay_meshes``."""
    inlay_meshes = list(inlay_meshes)
    if not centers:
        if verbose:
            print('[slab_screws] no rim point cleared the pockets / markers')
        return fixture_mesh, body_mesh, inlay_meshes
    holes = []
    for x, y in centers:
        h = generate_through_hole(SCREW_HOLE_DIAMETER)
        h.apply_translation([x, y, 0.0])
        holes.append(h)

    def _drill(mesh):
        for h in holes:
            mesh = trimesh.boolean.difference([mesh, h], engine='manifold', check_volume=False)
        return mesh

    fixture_out = _drill(fixture_mesh)
    body_out = fixture_out if body_mesh is fixture_mesh else _drill(body_mesh)
    inlay_outs = [_drill(m) for m in inlay_meshes]
    if verbose:
        print(f'[slab_screws] {len(centers)} plain {SCREW_HOLE_DIAMETER * 10:.0f} mm rim holes @ '
              f'{SCREW_PITCH:g} cm lattice: {[(round(x, 1), round(y, 1)) for x, y in centers]}')
    return fixture_out, body_out, inlay_outs


def widen_fixture_rim_for_markers(fixture_mesh, target_x, slab_top_z, verbose=True):
    """Union a plain slab-thick band onto the -X / +X edges so the ArUco perimeter strips
    have room, growing the total width up to (never past) ``target_x``. Slab layer only
    (z <= slab_top_z) -> the mold islands, the fixture Z height, the pickup poses and the
    plan are all untouched. Returns the fixture unchanged if it is already >= target_x."""
    b = fixture_mesh.bounds
    cur_x = b[1][0] - b[0][0]
    extend = max(0.0, (target_x - cur_x) / 2.0)
    if extend < 1e-3:
        return fixture_mesh
    bands = [
        trimesh.creation.box(bounds=[[b[0][0] - extend, b[0][1], 0.0],
                                     [b[0][0] + 1e-3, b[1][1], slab_top_z]]),
        trimesh.creation.box(bounds=[[b[1][0] - 1e-3, b[0][1], 0.0],
                                     [b[1][0] + extend, b[1][1], slab_top_z]]),
    ]
    out = trimesh.boolean.union([fixture_mesh] + bands, engine='manifold', check_volume=False)
    if verbose:
        print(f'[fixture_rim] widened {cur_x:.1f} -> {out.extents[0]:.1f} cm '
              f'(+{extend:.2f} cm per -X/+X edge) for the ArUco strips')
    return out


def run_fixture_gen(assembly_dir, log_dir, optimized, seed, render=False, markers='none',
                    marker_max_footprint=None):
    import pyglet
    pyglet.options["headless"] = not render

    precedence_path = os.path.join(log_dir, 'precedence.pkl')
    if not os.path.exists(precedence_path):
        print(f'[run_fixture_gen] {precedence_path} not found')
        return
    grasps_path = os.path.join(log_dir, 'grasps.pkl')
    if not os.path.exists(grasps_path):
        print(f'[run_fixture_gen] {grasps_path} not found')
        return

    with open(precedence_path, 'rb') as fp:
        G_preced = pickle.load(fp)
    with open(grasps_path, 'rb') as fp:
        grasps = pickle.load(fp)
    arm_type = grasps['arm']

    # bulkier grippers need more clearance between parts on the pickup board,
    # otherwise transport/switch goals at pickup collide with neighboring parts
    global PART_GAP
    if grasps['gripper'] == 'robotiq-140':
        PART_GAP = 4.0

    # the ArUco pickup fixture gets a wider / deeper gripper pass-through channel
    global MOLD_EDGE_OFFSET_GRIPPER
    if markers == 'aruco':
        MOLD_EDGE_OFFSET_GRIPPER = MOLD_EDGE_OFFSET_GRIPPER_ARUCO

    marker_cap = np.asarray(marker_max_footprint if marker_max_footprint is not None
                            else FIXTURE_MAX_FOOTPRINT, dtype=float)

    tree_path = os.path.join(log_dir, 'tree_opt.pkl') if optimized else os.path.join(log_dir, 'tree.pkl')
    if not os.path.exists(tree_path):
        print(f'[run_fixture_gen] {tree_path} not found')
        return
    with open(tree_path, 'rb') as fp:
        tree = pickle.load(fp)

    asset_folder = os.path.join(project_base_dir, './assets')
    if optimized:
        seq_optimizer = SequenceOptimizer(G_preced, grasps)
        sequence, grasps_sequence = seq_optimizer.get_sequence(tree)
    else:
        seq_planner = SequencePlanner(asset_folder, assembly_dir, G_preced, grasps, save_sdf=True, contact_eps=None)
        sequence, grasps_sequence = seq_planner.sample_sequence(tree, seed=seed)

    if sequence is None or grasps_sequence is None:
        print(f'[run_fixture_gen] No feasible sequence found in {tree_path}')
        return

    # get part meshes
    part_meshes_final = load_part_meshes(assembly_dir, transform='final')
    part_meshes_final = {k.replace('part', ''): v for k, v in part_meshes_final.items()}
    for part_id, part_mesh in part_meshes_final.items():
        part_mesh.apply_translation(get_assembly_center(arm_type))
    part_pos_dict_final, part_quat_dict_final = load_pos_quat_dict(assembly_dir, transform='final')
    part_pos_dict_final = {part_id: part_pos_dict_final[part_id] + get_assembly_center(arm_type) for part_id in part_meshes_final.keys()}
    part_cfg_final = {'mesh': part_meshes_final, 'pos': part_pos_dict_final, 'quat': part_quat_dict_final}

    for part_id, part_mesh in part_meshes_final.items():
        require_support_bounds_on_table(arm_type, part_mesh.bounds, f'final part {part_id}')

    min_fixture_y = get_fixture_min_y(arm_type)

    t_start = time()

    # get part orientation from grasps
    pose_info_individual = generate_individual_pose_info(part_cfg_final, sequence, grasps_sequence)

    bin_size = None
    while True: # 2d packing and make sure collision free with gripper

        # get pickup pose (relative to final pose)
        pose_pickup, bin_size = generate_pickup_pose(pose_info_individual, min_fixture_y, render=render)
        if bin_size is None:
            print(f'[run_fixture_gen] Bin size exceeds maximum size')
            return

        # get pickup meshes
        part_meshes_pickup, gripper_meshes_pickup = generate_pickup_meshes(part_cfg_final, sequence, grasps_sequence, grasps['gripper'], pose_pickup)

        # check part-gripper collision
        parts_to_buffer = check_part_gripper_collision(part_meshes_pickup, gripper_meshes_pickup, sequence)
        if len(parts_to_buffer) == 0:
            break
        else: # if collision, buffer parts
            for part_id in parts_to_buffer:
                pose_info_individual[part_id]['extent_x'] += DELTA_BUFFER_SIZE

    # generate fixture by subtracting part and gripper meshes
    fixture_mesh, part_translation = generate_fixture(part_meshes_pickup, gripper_meshes_pickup, bin_size, min_fixture_y)
    for part_id, part_mesh in part_meshes_pickup.items():
        part_mesh.apply_translation(part_translation)

    body_mesh, white_mesh, black_mesh, markers_meta = fixture_mesh, None, None, None
    if markers == 'none':
        # legacy path (used by run_kuka_pdz8_targets.sh for both assemblies): 4 countersunk
        # corner pads, no ArUco board, no footprint cap. Unchanged from before this feature.
        fixture_mesh = add_countersunk_pads_to_fixture(fixture_mesh, min_fixture_y)
    else:
        # --- markers == 'aruco': ArUco pickup fixture ---
        # the carved board packs tight; widen the slab rim in X up to marker_cap so the
        # ArUco markers have a bare perimeter strip. Slab layer only (z <= BOTTOM_THICKNESS)
        # -> pockets / Z height / pickup poses / plan untouched.
        fixture_mesh = widen_fixture_rim_for_markers(
            fixture_mesh, marker_cap[0], BOTTOM_THICKNESS)
        if np.any(fixture_mesh.extents[:2] > marker_cap + 0.05):
            raise ValueError(
                f'fixture footprint {np.round(fixture_mesh.extents[:2], 2).tolist()} cm exceeds '
                f'the {marker_cap.tolist()} cm cap; reduce PART_GAP or the gripper offsets, '
                f'or raise --marker-max-footprint (within the KUKA envelope)'
            )

        # flush multi-material ArUco board inlaid into the leftover slab perimeter. markers.json
        # carries each marker's relative pose (cm corners + a 4x4 T in metres) for fixture-pose
        # detection. The plan / pickup poses / fixture envelope are all left untouched.
        pickup_before = json.dumps(pose_pickup, sort_keys=True)
        bounds_before = fixture_mesh.bounds.copy()
        screw_corner_keepouts = slab_hole_corners(fixture_mesh)
        fixture_mesh, body_mesh, white_mesh, black_mesh, markers_meta = add_aruco_markers_to_fixture(
            fixture_mesh, min_fixture_y, BOTTOM_THICKNESS,
            screw_keepout_centers=screw_corner_keepouts)
        assert json.dumps(pose_pickup, sort_keys=True) == pickup_before, 'markers mutated pickup poses'
        assert np.allclose(fixture_mesh.bounds, bounds_before, atol=1e-3), 'markers moved the fixture bbox'
        n_markers = len(markers_meta.get('markers', []))
        if markers_meta.get('status') in ('no_fit', 'no_section') or n_markers < MARKERS_MIN:
            raise ValueError(
                f'ArUco placement produced {n_markers} marker(s) (status '
                f'{markers_meta.get("status")}); need >= {MARKERS_MIN}. The leftover slab '
                f'perimeter is too small - relax the footprint cap or the part/gripper spacing.'
            )
        assert n_markers <= MARKERS_MAX, f'expected <= {MARKERS_MAX} markers, got {n_markers}'
        if markers_meta.get('status') == 'markers_small':
            print(f'[run_fixture_gen] WARNING: {n_markers} ArUco markers placed but marker side '
                  f'{markers_meta["marker_size_cm"]:.2f} cm is below the 2.0 cm nominal (tight strip).')

        # plain 8 mm mounting-screw holes on the 5 cm lattice, drilled only around the slab
        # rim. Drilled into the inlay meshes too so the 3-way split stays exact if a forced
        # clamp corner grazes a marker pocket on a tight board.
        screw_centers = plan_slab_screw_holes(fixture_mesh, markers_meta, BOTTOM_THICKNESS)
        fixture_mesh, body_mesh, (white_mesh, black_mesh) = drill_slab_screw_holes(
            fixture_mesh, body_mesh, screw_centers, inlay_meshes=(white_mesh, black_mesh))
        assert abs((body_mesh.volume + white_mesh.volume + black_mesh.volume) - fixture_mesh.volume) < 1e-2, \
            'slab screw holes broke the body + white + black volume split'

    fixture_limit = get_fixture_blocking_size(arm_type)
    if np.any(fixture_mesh.extents[:2] > fixture_limit + 1e-6):
        raise ValueError(
            f'fixture footprint {fixture_mesh.extents[:2].tolist()} cm exceeds '
            f'configured KUKA limit {fixture_limit.tolist()} cm'
        )
    require_support_bounds_on_table(arm_type, fixture_mesh.bounds, 'fixture')
    for part_id, part_mesh in part_meshes_pickup.items():
        require_support_bounds_on_table(arm_type, part_mesh.bounds, f'pickup part {part_id}')
    fixture_size = fixture_mesh.vertices.max(axis=0)[:2] - fixture_mesh.vertices.min(axis=0)[:2]
    # print(f'assembly_dir: {assembly_dir}, fixture size: {fixture_size}, fixture area: {np.prod(fixture_size)}')

    scene = trimesh.Scene([fixture_mesh] + list(part_meshes_pickup.values()))
    if render:
        scene.show()

    # transform pickup pose from relative-to-final to global
    pose_pickup_global = {}
    for part_id, part_pose in pose_pickup.items():
        part_pose_global = get_transform_matrix(part_pose) @ get_transform_matrix_quat(part_cfg_final['pos'][part_id], part_cfg_final['quat'][part_id])
        part_pose_global[:3, 3] += part_translation
        pose_pickup_global[part_id] = get_pos_euler_from_transform_matrix(part_pose_global).tolist()

    fixture_dir = os.path.join(log_dir, 'fixture')
    os.makedirs(fixture_dir, exist_ok=True)
    with open(os.path.join(fixture_dir, 'pickup.json'), 'w') as fp:
        json.dump(pose_pickup_global, fp)
    fixture_mesh.export(os.path.join(fixture_dir, 'fixture.obj'))
    with open(os.path.join(fixture_dir, 'fixture.png'), 'wb') as fp:
        fp.write(scene.save_image(visible=False))

    # multi-material print + perception artifacts
    if markers_meta is not None:
        with open(os.path.join(fixture_dir, 'markers.json'), 'w') as fp:
            json.dump(markers_meta, fp, indent=2)
    if black_mesh is not None:
        body_mm  = body_mesh.copy();  body_mm.apply_scale(10.0)    # cm -> mm for the slicer
        white_mm = white_mesh.copy(); white_mm.apply_scale(10.0)
        black_mm = black_mesh.copy(); black_mm.apply_scale(10.0)
        body_mm.export(os.path.join(fixture_dir, 'fixture_body.stl'))
        white_mm.export(os.path.join(fixture_dir, 'fixture_markers_white.stl'))
        black_mm.export(os.path.join(fixture_dir, 'fixture_markers_black.stl'))
        try:  # single file, three coloured objects; optional (needs a 3mf writer)
            b, w, m = body_mm.copy(), white_mm.copy(), black_mm.copy()
            b.visual.face_colors = [120, 130, 140, 255]   # base skeleton - print any colour
            w.visual.face_colors = [245, 245, 245, 255]   # white border + white code modules
            m.visual.face_colors = [15, 15, 15, 255]      # black marker fill (border + modules)
            trimesh.Scene({'fixture_body': b,
                           'fixture_markers_white': w,
                           'fixture_markers_black': m}).export(
                os.path.join(fixture_dir, 'fixture.3mf'))
        except Exception as e:
            print(f'[run_fixture_gen] 3mf export skipped: {e}')

    stats_path = os.path.join(log_dir, 'stats.json')
    with open(stats_path, 'r') as fp:
        stats = json.load(fp)
    stats['fixture_gen'] = {'time': round(time() - t_start, 2)}
    with open(stats_path, 'w') as fp:
        json.dump(stats, fp)


if __name__ == '__main__':
    from argparse import ArgumentParser

    parser = ArgumentParser()
    parser.add_argument('--assembly-dir', type=str, required=True)
    parser.add_argument('--log-dir', type=str, required=True)
    parser.add_argument('--optimized', default=False, action='store_true')
    parser.add_argument('--seed', type=int, default=0)
    parser.add_argument('--render', default=False, action='store_true')
    parser.add_argument('--markers', choices=['none', 'aruco'], default='none',
                        help="'none' (default): legacy single-material fixture with 4 "
                             "countersunk corner pads (what run_kuka_pdz8_targets.sh uses). "
                             "'aruco': ArUco pickup fixture - widen the rim up to "
                             "--marker-max-footprint, inlay a flush 3-material ArUco board "
                             "(base skeleton + white border/code + black fill), drill 8 mm "
                             "mounting holes around the slab rim on the 5 cm grid, and emit "
                             "markers.json + the body / white / black STL trio.")
    parser.add_argument('--marker-max-footprint', type=float, nargs=2, metavar=('W', 'H'),
                        default=[25.0, 20.0],
                        help="--markers aruco only: hard cap (cm) for the widened ArUco fixture "
                             "footprint. Default 25 20 (plumbers_block, keeps it byte-identical). "
                             "Use 30 30 for a busier assembly such as cooling_manifold - the full "
                             "KUKA envelope. Never exceed 30 30.")
    args = parser.parse_args()

    run_fixture_gen(args.assembly_dir, args.log_dir, args.optimized, args.seed,
                    render=args.render, markers=args.markers,
                    marker_max_footprint=args.marker_max_footprint)
