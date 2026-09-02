"""Flush multi-material ArUco markers for the printed pickup fixture (KUKA / PDZ).

Ported and adapted from ``Fabrica/planning/utils/fixture_markers.py`` for the
dual-arm KUKA / PDZ fixture generator:

  * the caller (``run_fixture_gen.py``) widens the -X/+X slab rim up to a
    footprint cap (25 x 20 cm for ``plumbers_block``, 30 x 30 for
    ``cooling_manifold``) before calling in; this routine then inlays markers
    into whatever bare slab perimeter is left over once the part / gripper
    reliefs are carved;
  * the marker side is taken from the island bounding-box gap when that packs a
    full board (keeps ``plumbers_block`` byte-identical), otherwise it is
    stepped down to fit the actual clean strip (12 mm floor -> status
    ``markers_small``; below 3 markers -> ``no_fit``);
  * markers are packed along the -X, +X and +Y slab edges (never the -Y,
    robot-facing edge), as many as fit, drawing ids from one shared pool;
  * ``markers.json`` records, per marker, the corner points in the fixture-native
    cm frame **and** a 4x4 ``T_fixture_marker`` in **metres** (marker-local frame:
    axes parallel to the fixture frame, +Z up out of the slab top, identity
    rotation - the markers are coplanar) so a perception node can recover the
    fixture pose from a detected board.

Only ``DICT_4X4_50`` is bundled (``assets/aruco/dict_4x4_50.json``, a 6x6
``1=white / 0=black`` bit grid incl. the 1-module border). ``cv2.aruco`` is not
required at fixture-generation time.
"""

import os
import json

import numpy as np
import trimesh
from shapely.geometry import Point, Polygon
from shapely.ops import unary_union

_THIS_DIR = os.path.dirname(os.path.abspath(__file__))
_PROJECT_DIR = os.path.abspath(os.path.join(_THIS_DIR, '..', '..'))
DICT_PATH = os.path.join(_PROJECT_DIR, 'assets', 'aruco', 'dict_4x4_50.json')

# --- marker layout parameters (centimetres, Fabrica planning convention) ---
ARUCO_DICT = 'DICT_4X4_50'
MARKER_ID_POOL = list(range(50))   # assigned in order to however many markers fit
MARKER_SIZE_MAX = 3.0              # preferred black-square side (the OpenCV "marker"), cm
MARKER_SIZE_MIN = 2.0             # below this -> status 'markers_small' (still emitted)
MARKER_SIZE_ABS_MIN = 1.2        # below this a strip is treated as unusable
MARKERS_MIN = 3                 # a placement with fewer usable markers than this is 'no_fit'
MARKER_SIZE_STEP = 0.05        # granularity of the shrink-to-fit sweep, cm
QUIET_RATIO = 1.0 / 6.0         # white quiet zone each side, as a fraction of marker side (=1 module)
INLAY_DEPTH = 0.25             # black modules recessed this far below the slab top, cm
STRIP_MARGIN = 0.10           # min clearance from a marker tile to the slab edge, cm
ISLAND_CLEARANCE = 0.20      # keep tiles this far from the carved mold island, cm
SCREW_KEEPOUT = 1.0         # keep tiles this far from a forced corner screw-hole centre, cm
GRID = 6                   # 4x4 data + 1-module border ring


def load_marker_bits(dict_path=DICT_PATH):
    with open(dict_path) as fp:
        data = json.load(fp)
    return {int(k): np.asarray(v, dtype=int) for k, v in data['markers'].items()}, data['dictionary']


def _section_polygon(mesh, z):
    """Union of the closed XY polygons of ``mesh`` sliced at height ``z`` (world xy coords)."""
    path3d = mesh.section(plane_origin=[0.0, 0.0, z], plane_normal=[0.0, 0.0, 1.0])
    if path3d is None:
        return None
    path2d, _ = path3d.to_planar(to_2D=np.eye(4))
    polys = list(path2d.polygons_full)
    if not polys:
        return None
    return unary_union(polys)


def _marker_black_solid(bits, cx, cy, top_z, marker_size, inlay_depth):
    """Single watertight mesh of the black (0) region of the 6x6 grid, recessed ``inlay_depth``
    below ``top_z``. Row 0 -> +Y, col 0 -> -X. Adjacent black cells merge cleanly (shapely)."""
    module = marker_size / GRID
    x0 = cx - marker_size / 2.0
    y0 = cy - marker_size / 2.0
    squares = []
    for r in range(GRID):
        for c in range(GRID):
            if bits[r, c] != 0:
                continue  # white -> body material
            mx = x0 + c * module
            my = y0 + (GRID - 1 - r) * module
            squares.append(Polygon([(mx, my), (mx + module, my),
                                    (mx + module, my + module), (mx, my + module)]))
    region = unary_union(squares).buffer(1e-6).buffer(-1e-6)  # heal touching-edge slivers
    geoms = list(region.geoms) if region.geom_type == 'MultiPolygon' else [region]
    parts = []
    for g in geoms:
        solid = trimesh.creation.extrude_polygon(g, height=inlay_depth)
        solid.apply_translation([0.0, 0.0, top_z - inlay_depth])
        parts.append(solid)
    return trimesh.util.concatenate(parts) if len(parts) > 1 else parts[0]


def _marker_corners(cx, cy, top_z, marker_size):
    """OpenCV corner order (top-left, top-right, bottom-right, bottom-left) of the marker
    square (border included, quiet zone excluded), in the fixture native frame (cm)."""
    h = marker_size / 2.0
    return [
        [cx - h, cy + h, top_z],
        [cx + h, cy + h, top_z],
        [cx + h, cy - h, top_z],
        [cx - h, cy - h, top_z],
    ]


def _pack_strip(usable, axis, fixed, lo, hi, tile, verbose):
    """Pack as many ``tile``-side squares as fit along one strip, centred in ``[lo, hi]``.

    ``axis='x'`` -> the row runs along X at ``y = fixed``; ``axis='y'`` -> along Y at
    ``x = fixed``. A candidate square is kept only if it lies (almost) entirely inside
    ``usable``. Returns ``[(cx, cy), ...]``.
    """
    span = hi - lo
    if span < tile:
        return []
    n = int(span // tile)
    if n < 1:
        return []
    start = 0.5 * (lo + hi) - 0.5 * (n - 1) * tile
    half = tile / 2.0
    out = []
    for k in range(n):
        free_c = start + k * tile
        cx, cy = (free_c, fixed) if axis == 'x' else (fixed, free_c)
        poly = Polygon([(cx - half, cy - half), (cx + half, cy - half),
                        (cx + half, cy + half), (cx - half, cy + half)])
        if poly.difference(usable).area < 1e-3:
            out.append((cx, cy))
        elif verbose:
            print(f'[fixture_markers]   tile at ({cx:.1f}, {cy:.1f}) not clear -> skipped')
    return out


def _empty_meta(dict_name, status, **extra):
    meta = {
        'dictionary': dict_name,
        'units_corners': 'cm',
        'units_transform': 'm',
        'frame': 'fixture_native',
        'markers': [],
        'board_ids': [],
        'status': status,
    }
    meta.update(extra)
    return meta


def add_aruco_markers_to_fixture(fixture_mesh, min_fixture_y, slab_top_z,
                                 screw_keepout_centers=(), verbose=True):
    """Inlay a flush ArUco board into the bare slab perimeter of ``fixture_mesh``.

    ``screw_keepout_centers`` are the forced corner mounting-hole centres (native XY);
    marker tiles are kept ``SCREW_KEEPOUT`` clear of them so the drill step downstream can
    always place those four holes.

    Returns ``(fixture_mesh, body_mesh, markers_mesh, meta)`` where ``fixture_mesh`` is
    geometrically unchanged (the single-material reference solid), ``body_mesh`` is it minus
    the recessed black module prisms, ``markers_mesh`` is the union of those prisms, and
    ``meta`` is the ``markers.json`` payload. ``markers_mesh`` / ``meta['markers']`` are
    empty if nothing fits.
    """
    bits_by_id, dict_name = load_marker_bits()
    bounds0 = fixture_mesh.bounds.copy()

    slab_poly = _section_polygon(fixture_mesh, slab_top_z - 0.10)
    island_poly = _section_polygon(fixture_mesh, slab_top_z + 0.15)
    if slab_poly is None or island_poly is None:
        if verbose:
            print('[fixture_markers] could not slice slab / island; skipping markers')
        return fixture_mesh, fixture_mesh.copy(), None, _empty_meta(dict_name, 'no_section')

    sx_lo, sy_lo, sx_hi, sy_hi = slab_poly.bounds
    ix_lo, iy_lo, ix_hi, iy_hi = island_poly.bounds

    # solid slab top, minus the carved island (with clearance) and the forced corner holes
    usable = slab_poly.buffer(-STRIP_MARGIN).difference(island_poly.buffer(ISLAND_CLEARANCE))
    for c in screw_keepout_centers:
        usable = usable.difference(Point(float(c[0]), float(c[1])).buffer(SCREW_KEEPOUT))
    if usable.is_empty:
        return fixture_mesh, fixture_mesh.copy(), None, _empty_meta(dict_name, 'no_fit')

    # size the marker off the widest bare edge strip (-X, +X or +Y) as an upper bound.
    # This is the island *bounding box* gap - it can be optimistic when relief channels
    # (the descending-gripper pass-through, deep pockets) cut into the strip between the
    # bbox edge and the slab rim, which is common for a busier assembly than plumbers_block.
    strip_w = max(ix_lo - sx_lo, sx_hi - ix_hi, sy_hi - iy_hi)
    size_bbox = min(MARKER_SIZE_MAX,
                    (strip_w - 2 * STRIP_MARGIN - ISLAND_CLEARANCE) / (1.0 + 2 * QUIET_RATIO))

    def _pack(marker_size):
        """Every clean tile centre for ``marker_size``, packed along -X / +X / +Y and
        de-duplicated at the corners."""
        tile = marker_size * (1.0 + 2 * QUIET_RATIO)
        half = tile / 2.0
        cx_left = sx_lo + STRIP_MARGIN + half
        cx_right = sx_hi - STRIP_MARGIN - half
        cy_back = sy_hi - STRIP_MARGIN - half
        raw = []
        raw += _pack_strip(usable, 'y', cx_left, sy_lo + half, sy_hi - half, tile, False)
        raw += _pack_strip(usable, 'y', cx_right, sy_lo + half, sy_hi - half, tile, False)
        raw += _pack_strip(usable, 'x', cy_back, sx_lo + half, sx_hi - half, tile, False)
        uniq = []
        for cx, cy in raw:
            if all(abs(cx - ux) > half or abs(cy - uy) > half for ux, uy in uniq):
                uniq.append((cx, cy))
        return uniq

    # 1) try the bbox size first: for a fixture with a genuinely bare rim (plumbers_block)
    #    this packs a full board and the result is byte-for-byte the previous behaviour.
    marker_size = uniq = None
    if size_bbox >= MARKER_SIZE_ABS_MIN:
        cand_uniq = _pack(size_bbox)
        if len(cand_uniq) >= MARKERS_MIN:
            marker_size, uniq = size_bbox, cand_uniq

    # 2) otherwise shrink the marker until a real board (>= MARKERS_MIN) packs into the
    #    *actual* clean perimeter. Sweep downward from the bbox size (never up).
    if marker_size is None:
        sweep_hi = min(MARKER_SIZE_MAX, max(size_bbox, MARKER_SIZE_ABS_MIN))
        for cand in np.arange(sweep_hi, MARKER_SIZE_ABS_MIN - 1e-9, -MARKER_SIZE_STEP):
            cand_uniq = _pack(float(cand))
            if len(cand_uniq) >= MARKERS_MIN:
                marker_size, uniq = float(cand), cand_uniq
                break

    if marker_size is None:
        if verbose:
            print(f'[fixture_markers] no board of >= {MARKERS_MIN} markers fits the bare '
                  f'perimeter (bbox strip {strip_w:.2f} cm -> {size_bbox:.2f} cm marker); no fit')
        return fixture_mesh, fixture_mesh.copy(), None, _empty_meta(
            dict_name, 'no_fit', marker_size_cm=round(float(max(size_bbox, 0.0)), 4))

    tile = marker_size * (1.0 + 2 * QUIET_RATIO)
    status = 'ok' if marker_size >= MARKER_SIZE_MIN else 'markers_small'
    half = tile / 2.0

    if verbose:
        note = '' if marker_size == size_bbox else f' (shrunk from {size_bbox:.2f} cm bbox estimate)'
        print(f'[fixture_markers] bbox strip {strip_w:.2f} cm -> marker {marker_size:.2f} cm{note}, '
              f'tile {tile:.2f} cm, {len(uniq)} tiles, dict {dict_name}')

    placed = list(zip(MARKER_ID_POOL, uniq))

    prisms, markers_meta = [], []
    for mid, (cx, cy) in placed:
        prisms.append(_marker_black_solid(bits_by_id[mid], cx, cy, slab_top_z, marker_size, INLAY_DEPTH))
        T = np.eye(4)
        T[:3, 3] = [cx / 100.0, cy / 100.0, slab_top_z / 100.0]  # cm -> m, identity rotation
        corners_cm = _marker_corners(cx, cy, slab_top_z, marker_size)
        markers_meta.append({
            'id': int(mid),
            'size_cm': round(float(marker_size), 4),
            'size_m': round(float(marker_size) / 100.0, 6),
            'center_cm': [round(float(cx), 4), round(float(cy), 4), round(float(slab_top_z), 4)],
            'corners_cm': [[round(float(v), 4) for v in c] for c in corners_cm],
            # ready-to-use cv2.aruco.Board objPoints for THIS marker: the 4 corners in
            # metres, in the fixture frame, OpenCV order (TL, TR, BR, BL). Feed verbatim.
            'obj_points_m': [[round(float(v) / 100.0, 6) for v in c] for c in corners_cm],
            'T_fixture_marker_m': [[round(float(v), 6) for v in row] for row in T],
        })

    # the prisms are pairwise disjoint -> concatenate is a clean multi-body solid; one
    # manifold difference then splits the fixture into body + inlay with an exact volume
    # match. (Per-marker boolean loops leave more open edges on the recess rims.)
    markers_mesh = trimesh.util.concatenate(prisms) if len(prisms) > 1 else prisms[0]
    body_mesh = fixture_mesh
    for solid in prisms:  # per-marker: keeps every operand a clean single-body volume
        body_mesh = trimesh.boolean.difference([body_mesh, solid], engine='manifold', check_volume=False)

    assert np.allclose(body_mesh.bounds, bounds0, atol=1e-3), \
        f'marker inlay changed the fixture bounding box: {bounds0.tolist()} -> {body_mesh.bounds.tolist()}'
    if verbose and not body_mesh.is_watertight:
        print(f'[fixture_markers] NOTE: fixture_body.stl has '
              f'{len(trimesh.repair.broken_faces(body_mesh))} open edges on the ArUco recess '
              f'rims (PrusaSlicer auto-repairs on import); fixture.obj is watertight')

    marker_length_m = round(float(marker_size) / 100.0, 6)
    meta = {
        'dictionary': dict_name,
        'units_corners': 'cm',
        'units_transform': 'm',
        'frame': 'fixture_native',
        'frame_note': (
            'center_cm / corners_cm share the frame and scale of fixture.obj vertices (cm, '
            '+Z up out of the slab top). T_fixture_marker_m is the pose of the marker in that '
            'frame (marker-local -> fixture-native), in metres; marker-local axes are parallel '
            'to the fixture frame (+X->+X, +Y->+Y, +Z up) with identity rotation because the '
            'markers are coplanar on the slab top. corners_cm are in OpenCV order '
            '(TL, TR, BR, BL).'),
        'marker_size_cm': round(float(marker_size), 4),
        'marker_size_m': marker_length_m,
        'quiet_zone_cm': round(float(marker_size * QUIET_RATIO), 4),
        'inlay_depth_cm': INLAY_DEPTH,
        'plane_z_cm': round(float(slab_top_z), 4),
        # --- ready-to-use OpenCV recipe: the robot MUST read marker_length_m from here,
        #     NOT hardcode the nominal - the printed marker is rim-limited below MARKER_SIZE_MAX.
        'opencv': {
            'dictionary': dict_name,
            'marker_length_m': marker_length_m,
            'board_ids': [m['id'] for m in markers_meta],
            'board_obj_points_m': [m['obj_points_m'] for m in markers_meta],
            'usage': (
                'ids = np.array(board_ids); objp = np.array(board_obj_points_m, np.float32); '
                'board = cv2.aruco.Board(objp, cv2.aruco.getPredefinedDictionary('
                'cv2.aruco.%s), ids); estimatePoseBoard(...) -> T_camera_fixture in metres. '
                'For a single marker use marker_length_m with estimatePoseSingleMarkers.'
                % dict_name),
        },
        'markers': markers_meta,
        'board_ids': [m['id'] for m in markers_meta],
        'status': status,
    }
    # every place the marker length appears must agree with the actual corner geometry,
    # so the robot can read marker_length_m from anywhere and be right
    for m in markers_meta:
        p = np.asarray(m['obj_points_m'])
        side = float(np.linalg.norm(p[1] - p[0]))
        assert abs(side - marker_length_m) < 1e-6 and abs(m['size_m'] - marker_length_m) < 1e-9, \
            f'marker {m["id"]} length inconsistent: corners {side:.6f} m vs {marker_length_m:.6f} m'

    if verbose:
        print(f'[fixture_markers] placed {len(markers_meta)} markers: {meta["board_ids"]} '
              f'(status {status}); marker_length = {marker_length_m * 1000:.2f} mm')
    return fixture_mesh, body_mesh, markers_mesh, meta
