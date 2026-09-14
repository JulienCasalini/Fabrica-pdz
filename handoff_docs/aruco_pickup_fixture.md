# ArUco pickup fixture (KUKA / PDZ)

`planning/run_fixture_gen.py --markers aruco` builds a KUKA / PDZ pickup fixture
with a flush multi-material ArUco board, plain 8 mm mounting holes on a 5 cm
grid, and a wider / deeper gripper pass-through channel. It also writes
`fixture/markers.json` — the relative marker poses a perception node uses to
recover the fixture pose.

This mode is **opt-in**. `run_fixture_gen.py` defaults to `--markers none`, so
`planning/run_kuka_pdz8_targets.sh` and the shipped `logs/kuka_pdz8_table111x115`
plans produce exactly the pre-existing single-material fixture (4 countersunk
corner pads, no ArUco, `[0.8, 0.8, 0.4]` gripper mould offset).

This page documents the `plumbers_block` fixture in detail. The **five-command
recipe for any assembly** (and the `cooling_manifold` worked example) is in
[`aruco_pickup_fixture_quickstart.md`](aruco_pickup_fixture_quickstart.md).
`--marker-max-footprint W H` sets the widened-board cap: `25 20` (default,
`plumbers_block`, byte-identical) or `30 30` (full KUKA envelope, needed for
`cooling_manifold`). When the bare perimeter is tight the generator shrinks the
marker to fit (12 mm floor, `status: markers_small`) rather than failing.

---

## 1. What changed vs. the shipped fixture

| | `--markers none` (default, unchanged) | `--markers aruco` |
|---|---|---|
| Mounting holes | 4 countersunk corner pads (`add_countersunk_pads_to_fixture`) | **plain 8 mm through-bores on the 5 cm grid, rim only** — the outer ring of the lattice; 4 clamp corners forced + the rest of the ring where it clears pockets / marker footprints. No interior holes, no countersink. |
| Gripper mould offset | `MOLD_EDGE_OFFSET_GRIPPER = [0.8, 0.8, 0.4]` cm | `[1.2, 1.2, 2.5]` cm (`MOLD_EDGE_OFFSET_GRIPPER_ARUCO`) — wider XY wall gap, aggressively deeper vertical channel for the descending PDZ gripper |
| Rim | as carved (~20 × 20 cm) | `-X`/`+X` slab rim widened out to the **25 × 20 cm cap** (`FIXTURE_MAX_FOOTPRINT`), slab layer only |
| ArUco board | none | 6 markers, `DICT_4X4_50`, flush **3-material** inlay (base skeleton + white border/code + black fill) + `markers.json` |
| Extra outputs | — | `markers.json`, `fixture_body.stl`, `fixture_markers_white.stl`, `fixture_markers_black.stl`, `fixture.3mf` |

**The assembly plan never depends on any fixture parameter.** Sequence and
grasps come from `precedence.pkl` / `tree_opt.pkl` / `grasps.pkl`; the widen /
marker / hole / gripper-offset changes only reshape the board geometry.
`fixture/pickup.json` is asserted bit-identical to `--markers none` and, for the
regenerated run below, to the shipped reference.

New / changed code:

- `planning/utils/fixture_markers.py` — **new**. Ported from
  `Fabrica/planning/utils/fixture_markers.py`, adapted for multi-edge marker
  packing (`-X`/`+X`/`+Y`), a shared id pool, the `markers.json` schema in §3, and
  the **3-material** inlay (`_marker_inlay_solids` → pocket / white / black;
  returns `(fixture, body, white, black, meta)`).
- `planning/utils/fixture_countersunk.py` — `generate_through_hole()` added (plain
  cylindrical bore, no countersink).
- `planning/run_fixture_gen.py` — `--markers` flag; `widen_fixture_rim_for_markers`,
  `_slab_hole_lattice` / `slab_hole_corners` / `plan_slab_screw_holes` /
  `drill_slab_screw_holes`; the `aruco` branch in `run_fixture_gen`.
- `assets/aruco/dict_4x4_50.json` — the `DICT_4X4_50` bit grid, copied from
  Fabrica. Fixture generation itself needs no `cv2.aruco`.

---

## 2. Fixture geometry (last generation)

`assets/fabrica/plumbers_block`, `--optimized --markers aruco`, `kuka` / `pdz`.

- `fixture.obj` — watertight single-material reference solid, **25 × 20 × 4.5 cm**,
  origin at world `(0, 0, 0)`, `+Z` up, `z ∈ [0, 4.5]`, board `y ∈ [-62.7, -42.7]`.
  Used by motion planning, collision checks and `real_robot/prepare_fixture_printing.py`.
- Raw carved board ≈ 20 × 20 cm; the `-X`/`+X` slab rim (`z ≤ 0.5 cm`) is unioned
  out to 25 cm so the ArUco strips have bare slab. Pockets, Z height and
  `pickup.json` are untouched (asserted).
- **8 mm holes**: the 5 cm lattice is `x = -10, -5, 0, 5, 10`;
  `y = -60.2, -55.2, -50.2, -45.2` (centred). Only the **outer ring** is drilled
  (`x ∈ {-10, 10}` or `y ∈ {-60.2, -45.2}`) — interior points are never attempted.
  Last run: `(-10, -60.2)`, `(-10, -45.2)`, `(-5, -60.2)`, `(10, -60.2)`,
  `(10, -45.2)` (4 corners + 1). Plain through-bores, no countersink; envelope
  unchanged. Kept `HOLE_MARKER_CLR` clear of each marker's **white footprint**
  (pocket incl. white border), not just the black square.
- **Up to 6 ArUco markers** (`MARKERS_MAX`), `DICT_4X4_50` — 3 on the `-X` edge,
  3 on the `+X` edge, coplanar on the slab top (`z = 0.5 cm`), recessed
  `INLAY_DEPTH = 0.25 cm`. Ids are assigned **interleaved across the edges** (even
  ids `-X`, odd ids `+X`) so a board capped below one edge's capacity keeps a wide
  baseline. (The shipped `logs/kuka_pdz8_pb_aruco` reference predates the
  interleave and has ids `0–2` on `-X`, `3–5` on `+X`.)
- **3-material inlay** (see §4): the base skeleton is cut out under each marker
  by `marker_side + 2·white_border` and filled with a white solid (light data
  modules + the quiet-zone border frame) and a black solid (dark modules + the
  1-module border ring). `white_border = max(MARKER_WHITE_BORDER_CM,
  QUIET_RATIO·marker_side)` — 3.9 mm here. The skeleton can be printed any colour.
- How the markers interact with the parts / islands / screws / envelope:
  [`aruco_marker_displacement_analysis.md`](aruco_marker_displacement_analysis.md).
- **Marker side = 23.55 mm.** Rim-limited down from the 30 mm `MARKER_SIZE_MAX`
  (`min(MARKER_SIZE_MAX, (strip_w - 2·STRIP_MARGIN - ISLAND_CLEARANCE) /
  (1 + 2·QUIET_RATIO))`). 23.55 mm > the 20 mm `MARKER_SIZE_MIN` floor →
  `status: ok`. If detection range is marginal at the camera working distance,
  this is the number to revisit (needs footprint beyond 25 × 20, or a bolt-on
  plate).

---

## 3. `fixture/markers.json` — the robot-side lookup

Everything the perception side needs to turn a detected board into the fixture
pose. `corners` are in the **same cm frame as `fixture.obj` vertices**; the
OpenCV-ready fields are in **metres**.

```jsonc
{
  "dictionary": "DICT_4X4_50",
  "frame": "fixture_native",          // = fixture.obj vertex frame, cm, +Z up out of the slab
  "marker_size_cm": 2.355,
  "marker_size_m":  0.02355,          // OpenCV markerLength (black square incl. its 1-module border)
  "quiet_zone_cm":  0.3925,           // white border OUTSIDE the marker; not part of markerLength
  "white_border_cm": 0.3925,          // printed-white frame each side (max(MARKER_WHITE_BORDER_CM, 1 module))
  "inlay_depth_cm": 0.25,
  "plane_z_cm":     0.5,              // marker plane, in the fixture frame

  "opencv": {                         // <-- READ THE MARKER LENGTH FROM HERE. Do not hardcode
    "dictionary": "DICT_4X4_50",      //     the 30 mm nominal - the printed marker is rim-limited.
    "marker_length_m": 0.02355,
    "board_ids": [0, 1, 2, 3, 4, 5],
    "board_obj_points_m": [ /* 6 x [TL,TR,BR,BL] x [x,y,z], metres, fixture frame */ ],
    "usage": "ids=np.array(board_ids); objp=np.array(board_obj_points_m,np.float32); board=cv2.aruco.Board(objp, cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), ids); estimatePoseBoard(...) -> T_camera_fixture (metres). Single marker: use marker_length_m with estimatePoseSingleMarkers."
  },

  "markers": [
    {
      "id": 0,
      "size_cm": 2.355, "size_m": 0.02355,
      "center_cm":  [-10.83, -55.84, 0.5],
      "corners_cm": [[..],[..],[..],[..]],       // OpenCV order TL, TR, BR, BL (cm, fixture frame)
      "white_footprint_cm": [[..],[..],[..],[..]], // recessed pocket / white-border outline (screw keep-out)
      "obj_points_m": [[..],[..],[..],[..]],     // same 4 corners in metres - this marker's Board objPoints
      "T_fixture_marker_m": [[1,0,0,tx],[0,1,0,ty],[0,0,1,tz],[0,0,0,1]]
    }
    // ... ids 1..5
  ],
  "board_ids": [0,1,2,3,4,5],
  "status": "ok"                       // ok | markers_small (<20 mm) | no_fit | no_section
}
```

### Marker length — the one number not to get wrong

`marker_size_m` / `opencv.marker_length_m` / every `markers[*].size_m` are the
**same value** (asserted in `fixture_markers.py`) and equal the side of the
detectable black square — the 6 × 6 module grid **including its 1-module black
border**, i.e. the outer edge of what `cv2.aruco.detectMarkers` returns. The
white `quiet_zone` sits outside that and is **not** part of the length.

Because the strip is narrow, the printed side is **23.55 mm, not the 30 mm
`MARKER_SIZE_MAX`**. Any robot-side pose estimate must take the length from
`markers.json` (`opencv.marker_length_m`), never a constant. Re-read it after
every fixture regeneration — the strip width, and therefore the marker size, can
shift.

### Marker-local frame

`T_fixture_marker_m` is the pose of the marker **in the fixture frame**
(marker-local → fixture-native), in metres. The markers are coplanar, so the
rotation is identity: marker-local `+X`→ fixture `+X`, `+Y`→ `+Y`, `+Z` up out of
the slab. Translation is the marker centre.

### Recovering the fixture pose

Build one `cv2.aruco.Board` from `opencv.board_ids` + `opencv.board_obj_points_m`
(or per marker from `obj_points_m`) and call `estimatePoseBoard` →
`T_camera_fixture` directly, in metres, with the fixture origin at world
`(0,0,0)` of `fixture.obj`. From there apply the native → graspplanning /
native → gazebo transforms in
[`kuka_plumbers_block_fixture_pose_handoff.md`](../kuka_plumbers_block_fixture_pose_handoff.md)
(and the KUKA 2.5 cm base-riser note) as needed. The printed part carries no
scale metadata; the mm → cm factor is fixed (÷10).

---

## 4. Multi-material print files (`fixture/`) — 3 objects

| File | Role |
|---|---|
| `fixture_body.stl` | **base skeleton** = fixture minus the recessed marker pockets. **Millimetres** (`×10`). Filament 1 — **any colour**. A few open edges on the recess rims — PrusaSlicer auto-repairs on import; `fixture.obj` itself is watertight. |
| `fixture_markers_white.stl` | the **"white" inlay**: light data modules + the border frame (quiet zone) around every marker, 2.5 mm deep. **Millimetres.** Filament 2 — matte white, **or a light saturated matte yellow** (see "Filament choice" below). |
| `fixture_markers_black.stl` | the **black** inlay: dark data modules + each marker's 1-module border ring, 2.5 mm deep. **Millimetres.** Filament 3 (matte black — keep it genuinely dark). |
| `fixture.3mf` | all three objects, coloured and aligned, one file. Best-effort. |
| `fixture.obj` | single-material collision / reference solid — **not** for printing. |
| `markers.json` | perception input (§3) — stays on the planning / perception side, never goes to the slicer. |

`vol(fixture_body) + vol(fixture_markers_white) + vol(fixture_markers_black) ==
vol(fixture.obj) × 1000` (exact split; the rim 8 mm holes are drilled into the
body and never touch the inlay). White + black together tile each recessed pocket
exactly. Slice per `Fabrica/docs/printing_aruco_quickstart.md` §2 (matte
filaments, ironing on the topmost surface, raised dark→light purge, wipe tower
on, 0.15–0.20 mm layers → the 2.5 mm inlay is 12–17 opaque layers). The base
skeleton no longer has to be a light colour — the quiet zone is real light
filament now.

### Filament choice for the "white" inlay

`cv2.aruco.detectMarkers` thresholds on **luminance**, not hue, so the light inlay
does not have to be white — **a light, saturated matte yellow works** (pure yellow
is ~226/255 in greyscale vs 255 for white; the dark modules are ~20). OpenCV's
adaptive threshold has ample margin at that contrast.

- Use lemon / standard yellow. **Avoid** mustard, gold, amber or any translucent
  yellow — they drop the luminance and cause missed detections.
- Keep filament 3 genuinely dark and matte; the black/light *ratio* is what
  matters.
- Margin is thinner on the small-marker footprints (`status: markers_small`,
  12–20 mm) and at long camera range — prefer white there, and shoot a test frame
  at the real working distance either way.
- The border frame is part of this same object, so it takes the inlay colour too;
  it only needs to contrast with each marker's black border ring.
- `fixture.3mf` tags this object near-white (`[245,245,245]`) as a slicer display
  hint only — load whatever filament you like, the geometry is unaffected.

---

## 5. Regenerate (fixture + motion plan only, Plumber's block)

The assembly sequence and grasps are reused from the shipped reference; fixture
geometry never changes them.

```bash
source ~/miniconda3/etc/profile.d/conda.sh && conda activate fabrica-kuka-pdz8

REF=logs/kuka_pdz8_table111x115/plumbers_block
OUT=logs/kuka_pdz8_pb_aruco/plumbers_block

python planning/prepare_kuka_pdz8_reproduction.py --reference-dir "$REF" --output-dir "$OUT"
cp "$REF"/grasps.pkl "$REF"/tree_opt.pkl "$OUT"/

python planning/run_fixture_gen.py \
  --assembly-dir assets/fabrica/plumbers_block --log-dir "$OUT" \
  --optimized --markers aruco

python planning/run_motion_plan_reliable.py \
  --assembly-dir assets/fabrica/plumbers_block --log-dir "$OUT" \
  --optimized --seeds 0,1,2,3,4

python - <<'PY'
from planning.validate_assembly_motion import validate
print(validate('assets/fabrica/plumbers_block', 'logs/kuka_pdz8_pb_aruco/plumbers_block'))
PY
```

Last run: motion planning accepted on seed 0, first attempt. Fresh dense
validation `success: True`, `failures: []`, **4 insertion segments / 952
samples** — identical to the shipped reference. `pickup.json` bit-identical to
`logs/kuka_pdz8_table111x115/plumbers_block/fixture/pickup.json`.

Regenerating the fixture makes any existing `motion.pkl` / `commands.pkl` /
`traj.npy` in that log dir stale — re-run motion planning if the pickup approach
must match.

---

## 6. Tunables (`planning/run_fixture_gen.py`, `planning/utils/fixture_markers.py`)

| Constant | Value | Meaning |
|---|---|---|
| `--marker-max-footprint` / `FIXTURE_MAX_FOOTPRINT` | `[25, 20]` cm default | hard cap for the widened board; regeneration raises if it is still exceeded. Pass `30 30` for a busier assembly (`cooling_manifold`). Never above `30 30` (the modelled KUKA table limit). |
| `MOLD_EDGE_OFFSET_GRIPPER_ARUCO` | `[1.2, 1.2, 2.5]` cm | gripper pass-through channel inflation (`aruco` path only) |
| `SCREW_PITCH` / `SCREW_HOLE_DIAMETER` | `5.0` / `0.8` cm | mounting-hole grid pitch / plain bore diameter. Only the lattice's **outer ring** is drilled — `plan_slab_screw_holes` never tries interior points. |
| `HOLE_EDGE_INSET` / `HOLE_ISLAND_CLR` / `HOLE_MARKER_CLR` | `1.1` / `1.0` / `0.7` cm | hole keep-outs from slab edge / pocket / ArUco **white footprint** (pocket incl. border) |
| `MARKER_WHITE_BORDER_CM` | `0.20` cm | **min** printed-white frame outside the detectable square. Effective border = `max(this, QUIET_RATIO·marker_side)`, so the ArUco quiet zone is always white regardless of the skeleton colour. |
| `MARKERS_MIN` / `MARKERS_MAX` | `2` / `6` | regeneration fails below `MARKERS_MIN` placed markers (`no_fit`); never more than `MARKERS_MAX` are placed (extra clean tiles dropped, edges interleaved so a capped board keeps a wide baseline). The size sweep is biggest-first and stops at the first side that packs `>= MARKERS_MIN`, so a **bigger marker always wins over a smaller-but-more-numerous** board. |
| `MARKER_SIZE_MAX` / `MARKER_SIZE_MIN` | `3.0` / `2.0` cm | preferred side / warn-below (`status: markers_small`) |
| `MARKER_SIZE_ABS_MIN` / `MARKER_SIZE_STEP` | `1.2` / `0.05` cm | shrink-to-fit floor / sweep granularity. `fixture_markers.py` sizes the marker off the island *bounding box* first (keeps `plumbers_block` identical); if that does not pack `>= MARKERS_MIN` (2) clean tiles it steps the marker down from there to the floor, stopping at the first (largest) side that reaches 2. |
| `INLAY_DEPTH` | `0.25` cm | white + black inlay recess depth = inlay-filament thickness |
| `QUIET_RATIO` | `1/6` | white quiet zone each side (1 module) |
| `STRIP_MARGIN` / `ISLAND_CLEARANCE` / `SCREW_KEEPOUT` | `0.10` / `0.20` / `1.0` cm | marker-tile clearances from slab edge / island / forced corner hole |
