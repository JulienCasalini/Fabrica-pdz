import numpy as np


# --- real kuka workcell (measured July 2026) ---
# frame convention: origin between the two base centers at table height,
# x toward the move arm (right), workspace toward -y, z up from the table top
KUKA_BASE_X = 42.0          # base centers are 84cm apart
KUKA_BASE_Y = 10.0          # internal convention (kept from the validated planning setup)
KUKA_BASE_Z = 2.5           # arms sit on 2.5cm steel blocks, not on the table
KUKA_BLOCK_SIZE = np.array([27.0, 23.0, 2.5])  # steel mounting block (x, y, z)
KUKA_BASE_BACK_OFFSET = 11.3  # base center to base back face (iiwa7 link0 extent)
KUKA_TABLE_BACK_Y = KUKA_BASE_Y + KUKA_BASE_BACK_OFFSET + 6.0   # blocks are 6cm from the back edge
KUKA_TABLE_WIDTH = 2 * KUKA_BASE_X + KUKA_BLOCK_SIZE[0]         # table ends at the outer block edges: 111cm
KUKA_FREE_FRONT = 86.0                                          # front extension: 56 + ~30cm
KUKA_TABLE_DEPTH = 6.0 + KUKA_BLOCK_SIZE[1] + KUKA_FREE_FRONT  # 115cm total depth
KUKA_TABLE_FRONT_Y = KUKA_TABLE_BACK_Y - KUKA_TABLE_DEPTH
KUKA_FIXTURE_MAX_SIZE = np.array([30.0, 30.0])
KUKA_FIXTURE_BLOCKING_HEIGHT = 5.0


def get_board_dx():
    return 2.5


def get_move_arm_pos(arm_type):
    dx = get_board_dx()
    if arm_type == 'xarm7':
        return np.array([14.5 * dx, 10 * dx, 0])
    elif arm_type == 'panda':
        return np.array([18 * dx, 8 * dx, 0])
    elif arm_type == 'ur5e':
        return np.array([18 * dx, 10 * dx, 0])
    elif arm_type == 'kuka':
        return np.array([KUKA_BASE_X, KUKA_BASE_Y, KUKA_BASE_Z])
    else:
        raise NotImplementedError


def get_hold_arm_pos(arm_type):
    dx = get_board_dx()
    if arm_type == 'xarm7':
        return np.array([-14.5 * dx, 10 * dx, 0])
    elif arm_type == 'panda':
        return np.array([-18 * dx, 8 * dx, 0])
    elif arm_type == 'ur5e':
        return np.array([-18 * dx, 10 * dx, 0])
    elif arm_type == 'kuka':
        return np.array([-KUKA_BASE_X, KUKA_BASE_Y, KUKA_BASE_Z])
    else:
        raise NotImplementedError


def get_dual_arm_pos(arm_type):
    return get_move_arm_pos(arm_type), get_hold_arm_pos(arm_type)


def get_single_arm_pos(arm_type):
    return get_move_arm_pos(arm_type)


def get_move_arm_euler(arm_type=None):
    return np.array([0, 0, -np.pi / 2])


def get_hold_arm_euler(arm_type=None):
    return np.array([0, 0, -np.pi / 2])


def get_dual_arm_euler(arm_type=None):
    return get_move_arm_euler(arm_type), get_hold_arm_euler(arm_type)


def get_single_arm_euler(arm_type=None):
    return get_move_arm_euler(arm_type)


def get_arm_box_height(arm_type):
    # kuka iiwa7 is taller than panda (elbow apex ~84cm at the arched rest pose)
    return 100.0 if arm_type == 'kuka' else 80.0


def get_arm_box_back(arm_type):
    # +y allowance behind the bases: kuka's pickup board sits further back
    # (get_fixture_min_y) so the wrist must be allowed to reach deeper rows
    return 70.0 if arm_type == 'kuka' else 50.0


def get_move_arm_box(arm_type):
    arm_pos = get_move_arm_pos(arm_type).copy()
    arm_pos[2] = 0.0 # the box floor is the table, not the mounting block top
    return arm_pos - np.array([100.0, 100.0, 0.0]), arm_pos + np.array([30.0, get_arm_box_back(arm_type), get_arm_box_height(arm_type)])


def get_hold_arm_box(arm_type):
    arm_pos = get_hold_arm_pos(arm_type).copy()
    arm_pos[2] = 0.0 # the box floor is the table, not the mounting block top
    return arm_pos - np.array([30.0, 100.0, 0.0]), arm_pos + np.array([100.0, get_arm_box_back(arm_type), get_arm_box_height(arm_type)])


def get_dual_arm_box(arm_type):
    return get_move_arm_box(arm_type), get_hold_arm_box(arm_type)


def get_single_arm_box(arm_type):
    return get_move_arm_box(arm_type)


def get_assembly_center(arm_type):
    import os
    if arm_type == 'kuka' and os.environ.get('FABRICA_KUKA_ASSEMBLY_CENTER'):
        # per-assembly placement override, used by the placement sweep and the online
        # planner; "x,y" or "x,y,z" (z>0 = assembly raised on a riser board)
        vals = [float(v) for v in os.environ['FABRICA_KUKA_ASSEMBLY_CENTER'].split(',')]
        return np.array([vals[0], vals[1], vals[2] if len(vals) > 2 else 0.0])
    dx = get_board_dx()
    if arm_type == 'xarm7':
        return np.array([0, -6 * dx, 0])
    elif arm_type == 'panda':
        return np.array([0, -6 * dx, 0])
    elif arm_type == 'ur5e':
        return np.array([0, -6 * dx, 0])
    elif arm_type == 'kuka':
        return np.array([0, -6 * dx, 0])
    else:
        raise NotImplementedError


def get_fixture_min_y(arm_type):
    import os
    dx = get_board_dx()
    if arm_type == 'xarm7':
        return 6 * dx
    elif arm_type == 'panda':
        return 4 * dx
    elif arm_type == 'ur5e':
        return 6 * dx
    elif arm_type == 'kuka':
        if os.environ.get('FABRICA_KUKA_FIXTURE_MIN_Y'):
            return float(os.environ['FABRICA_KUKA_FIXTURE_MIN_Y'])
        # Use the added front extension. A 30cm-deep fixture occupies
        # y=[-62.7,-32.7]. With the fixture modelled at its physical 5cm height
        # (not as the legacy 1m-tall exclusion wall), all required pickup IKs
        # succeed for both assemblies and 25cm remains free at the front edge.
        # KUKA_FIXTURE_MIN_Y_NUDGE (planning/config.py) pulls the board toward
        # the arms so a wider PART_GAP pack stays reachable.
        from planning.config import KUKA_FIXTURE_MIN_Y_NUDGE
        return KUKA_TABLE_FRONT_Y + 25.0 + KUKA_FIXTURE_MIN_Y_NUDGE
    else:
        raise NotImplementedError


def get_workcell_obstacle_boxes(arm_type):
    '''
    Static obstacles beyond the ground plane, as (lower, upper) AABBs in cm.
    For the real kuka cell these are the two steel mounting blocks.
    '''
    if arm_type != 'kuka':
        return []
    boxes = []
    for sx in (1.0, -1.0):
        cx = sx * KUKA_BASE_X
        block_back_y = KUKA_BASE_Y + KUKA_BASE_BACK_OFFSET
        lower = np.array([cx - KUKA_BLOCK_SIZE[0] / 2, block_back_y - KUKA_BLOCK_SIZE[1], 0.0])
        upper = np.array([cx + KUKA_BLOCK_SIZE[0] / 2, block_back_y, KUKA_BLOCK_SIZE[2]])
        boxes.append((lower, upper))
    return boxes


def get_table_bounds(arm_type):
    '''
    Usable table surface as ((xmin, ymin), (xmax, ymax)) at z=0, or None if unbounded.
    '''
    if arm_type != 'kuka':
        return None
    half_width = KUKA_TABLE_WIDTH / 2
    return (np.array([-half_width, KUKA_TABLE_FRONT_Y]), np.array([half_width, KUKA_TABLE_BACK_Y]))


def get_fixture_blocking_size(arm_type):
    """Conservative fixture footprint used during grasp generation, in cm."""
    if arm_type == 'kuka':
        return KUKA_FIXTURE_MAX_SIZE.copy()
    return np.array([30.0, 50.0])


def get_fixture_blocking_height(arm_type):
    """Conservative pre-generation fixture height, in cm."""
    return KUKA_FIXTURE_BLOCKING_HEIGHT if arm_type == 'kuka' else 100.0


def require_support_bounds_on_table(arm_type, bounds, label, tolerance=1e-6):
    """Raise when a supported fixture/part footprint leaves the physical table."""
    table_bounds = get_table_bounds(arm_type)
    if table_bounds is None:
        return
    lower, upper = np.asarray(bounds)[0, :2], np.asarray(bounds)[1, :2]
    table_lower, table_upper = table_bounds
    if np.any(lower < table_lower - tolerance) or np.any(upper > table_upper + tolerance):
        raise ValueError(
            f'{label} footprint [{lower.tolist()}, {upper.tolist()}] cm is outside '
            f'table [{table_lower.tolist()}, {table_upper.tolist()}] cm'
        )
