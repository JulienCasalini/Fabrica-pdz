# Quickstart: ArUco pickup fixture for a new KUKA / PDZ assembly

Regenerate any KUKA / PDZ pickup fixture with a flush multi-material ArUco board,
plain 8 mm mounting holes on a 5 cm grid, and a wider / deeper gripper
pass-through channel — **without touching the reviewed assembly sequence, grasps
or precedence graph**. The fixture is pure tooling geometry; it never feeds back
into the plan.

Worked here for `cooling_manifold`. The same five commands apply to any
assembly under `assets/fabrica/` that already has a validated KUKA / PDZ plan in
`logs/kuka_pdz8_table111x115/<assembly>/`.

Deep dive (schema, print flow, every tunable, the fixture-pose recipe):
[`aruco_pickup_fixture.md`](aruco_pickup_fixture.md).

---

## 0. Prerequisites

- The dedicated env from `REPRODUCE_KUKA_PDZ8.md` §3:
  ```bash
  source ~/miniconda3/etc/profile.d/conda.sh && conda activate fabrica-kuka-pdz8
  ```
- A shipped, dense-validated reference plan for the assembly:
  `logs/kuka_pdz8_table111x115/<assembly>/` containing `precedence.pkl`,
  `contact.pkl`, `grasps.pkl`, `tree_opt.pkl`.

## 1. The five commands

```bash
ASSEMBLY=cooling_manifold                       # <-- the only thing to change
REF=logs/kuka_pdz8_table111x115/$ASSEMBLY
OUT=logs/kuka_pdz8_cm_aruco/$ASSEMBLY           # a fresh dir; the driver refuses a non-empty one

# 1a. seed the run from the reviewed precedence + contact graphs
python planning/prepare_kuka_pdz8_reproduction.py --reference-dir "$REF" --output-dir "$OUT"

# 1b. reuse the reviewed grasps + optimised assembly tree verbatim
cp "$REF"/grasps.pkl "$REF"/tree_opt.pkl "$OUT"/

# 1c. ArUco fixture. --marker-max-footprint is the hard cap for the widened board:
#     25 20  -> plumbers_block (default; keeps that fixture byte-identical)
#     30 30  -> cooling_manifold and any busier assembly (the full KUKA envelope)
python planning/run_fixture_gen.py \
  --assembly-dir assets/fabrica/$ASSEMBLY --log-dir "$OUT" \
  --optimized --markers aruco --marker-max-footprint 30 30

# 1d. re-plan the pickup / transport motion against the new fixture geometry
python planning/run_motion_plan_reliable.py \
  --assembly-dir assets/fabrica/$ASSEMBLY --log-dir "$OUT" \
  --optimized --seeds 0,1,2,3,4

# 1e. independent dense insertion + collision replay
python - <<PY
from planning.validate_assembly_motion import validate
print(validate('assets/fabrica/$ASSEMBLY', '$OUT'))
PY
```

`run_motion_plan_reliable.py` tries the seeds in order and keeps the first plan
that passes the dense replay; if every seed fails it restores the previous
artifacts untouched. Budget ~5 min for `plumbers_block`, ~10–15 min for
`cooling_manifold`; RRT wall-clock is not deterministic across CPUs.

## 2. Choosing `--marker-max-footprint`

The `--markers aruco` path widens the `-X` / `+X` slab rim (slab layer only,
`z <= 0.5 cm`) up to this cap so the markers get a bare perimeter strip. The
mould pockets, the fixture Z height, `pickup.json` and the plan are never
affected by the widening.

| Assembly | Cap | Why |
|---|---|---|
| `plumbers_block` | `25 20` (default) | carved board packs to ~20 × 20; 25 × 20 leaves a wide bare rim. Matches the shipped `logs/kuka_pdz8_pb_aruco` reference byte-for-byte. |
| `cooling_manifold` | `30 30` | 7 parts + deep gripper reliefs fill the board; needs the full KUKA `KUKA_FIXTURE_MAX_SIZE` (30 × 30 cm) envelope to expose a strip. |
| a new assembly | start at `30 30` | never exceed `30 30` — that is the modelled KUKA table limit (`get_fixture_blocking_size('kuka')`). |

If the leftover perimeter is still too tight for a 30 mm marker, the generator
now **shrinks the marker to fit** the real clean strip (down to a 12 mm floor)
instead of failing: watch for `status: markers_small` / the
`shrunk from … bbox estimate` line and re-check detection range at your camera
working distance. It only errors (`no_fit`) if fewer than 3 markers of ≥ 12 mm
can be placed — then relax the part / gripper spacing or accept no ArUco board
for that assembly.

## 3. What you get (all under `"$OUT"/fixture/`)

| File | Role |
|---|---|
| `fixture.obj` | watertight single-material reference solid (collision / motion planning). **Not for printing.** |
| `markers.json` | perception input / robot-side lookup — see below. Stays on the planning side. |
| `fixture_body.stl` + `fixture_markers.stl` | multi-material print pair, **millimetres** (`×10`): light body + dark recessed (2.5 mm) ArUco modules. `vol(body) + vol(markers) == vol(fixture.obj) × 1000`. |
| `fixture.3mf` | both objects, coloured and aligned, one file (best-effort). |
| `pickup.json` | the per-part pickup layout — **asserted unchanged** vs the shipped `--markers none` fixture. |

Slice per `Fabrica/docs/printing_aruco_quickstart.md` §2 (matte filaments,
ironing on the topmost surface, raised black→white purge, wipe tower on,
0.15–0.20 mm layers → the 2.5 mm inlay is 12–17 opaque black layers). The body
STL carries a few open edges on the recess rims — PrusaSlicer auto-repairs on
import; `fixture.obj` itself is watertight.

## 4. `markers.json` — the one number not to hardcode

`markers.json` gives everything perception needs to turn a detected board into
the fixture pose. `corners_cm` share the frame and scale of `fixture.obj`
vertices (cm, `+Z` up); the OpenCV-ready fields (`obj_points_m`,
`opencv.board_obj_points_m`, `opencv.marker_length_m`) are in **metres**.

**Read the marker length from `opencv.marker_length_m`, never a constant.** The
printed side is rim-limited and moves with the fixture geometry: `plumbers_block`
is **23.55 mm**, this `cooling_manifold` board is **30.00 mm**. Re-read the file
after every regeneration.

Fixture-pose recipe (unchanged from the deep-dive doc):

```python
import numpy as np, cv2, json
mk = json.load(open('fixture/markers.json'))
oc = mk['opencv']
ids  = np.array(oc['board_ids'])
objp = np.array(oc['board_obj_points_m'], np.float32)          # (N, 4, 3) metres, fixture frame
board = cv2.aruco.Board(objp, cv2.aruco.getPredefinedDictionary(
            getattr(cv2.aruco, oc['dictionary'])), ids)
# detectMarkers -> matchImagePoints -> solvePnP  ==>  T_camera_fixture (metres),
# fixture origin at world (0,0,0) of fixture.obj. Then apply the
# native->graspplanning / native->gazebo transforms + the KUKA 2.5 cm base-riser
# note on the perception side.
```

## 5. This run — `cooling_manifold` result

```
fixture.obj      30 × 25 × 4.5 cm, watertight, within the 30 × 30 KUKA cap
markers.json     DICT_4X4_50, ids 0–5, 6 markers @ 30.00 mm, status ok
                 3 on the -X edge (x = -12.9 cm), 3 on the +X edge (x = 12.9 cm),
                 coplanar at z = 0.5 cm
mounting holes   11 plain 8 mm through-bores on the 5 cm grid
pickup.json      identical to logs/kuka_pdz8_table111x115/cooling_manifold to 1e-14
body+markers     volume split exact (Δ < 0.05 mm³)
motion plan      seed 0 failed the move-arm transport path; seed 1 accepted
                 (2nd attempt, ~460 s). Dense validation success: True,
                 failures: [], 6 insertion segments / 796 samples, 51 intended
                 terminal ground-contact samples — identical to the shipped
                 reference. Only the fixture footprint changed
                 ([-15,15]×[-62.7,-37.7] cm), still within_table.
```

Plan directory: `logs/kuka_pdz8_cm_aruco/cooling_manifold/` — `motion.pkl` +
`grasps.pkl` + `commands.pkl` + `fixture/`, the set the executor / viewer /
validator consume. `REPRODUCE_KUKA_PDZ8.md` §7 lists all four plan locations
(shipped and ArUco, both assemblies).

Regenerating the fixture makes any existing `motion.pkl` / `commands.pkl` /
`traj.npy` in that log dir stale — step 1d rebuilds them.

## 6. Watch the re-planned motion

Same viewer as `REPRODUCE_KUKA_PDZ8.md` §4, pointed at the ArUco run's log root
(`kuka_pdz8_cm_aruco` here). Needs a desktop OpenGL session; planning and
validation do not.

Record an MP4 (writes `records/opengl/<log-root>/<assembly>.mp4`):

```bash
# on a native desktop session
bash rendering/run_rendering_opengl.sh kuka_pdz8_cm_aruco "$ASSEMBLY"

# headless attempt (xvfb; can still fail on some GL drivers)
bash rendering/run_rendering_opengl.sh kuka_pdz8_cm_aruco "$ASSEMBLY" --headless
```

Open the interactive viewer paused on the first frame, with variable-speed
playback:

```bash
bash rendering/run_rendering_opengl.sh kuka_pdz8_cm_aruco "$ASSEMBLY" --paused
```

Controls: `Space` plays/pauses; `S` / `F` slow down / speed up playback by 1.25×
per press (prints `speed = N x`); left-drag orbits, `Shift`+left-drag pans, the
mouse wheel zooms; `V` prints the camera coordinates. `--paused` cannot be
combined with `--headless`.

These render outputs land under `records/opengl/kuka_pdz8_cm_aruco/` and are
gitignored (only `records/opengl/kuka_pdz8_table111x115/**` is checked in) — they
are reproducible from the command above.

## 7. Safety boundary

Offline collision / kinematic / table-footprint results only. Not authorization
to execute on the physical cell — see `REPRODUCE_KUKA_PDZ8.md` "Safety boundary".

