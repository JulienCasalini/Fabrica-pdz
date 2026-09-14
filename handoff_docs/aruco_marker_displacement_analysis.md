# How the ArUco markers interact with the rest of the fixture

`planning/run_fixture_gen.py --markers aruco`. This note answers one question: **when
the marker board is inlaid, what else on the fixture can it move, shrink or push
out — and what is provably untouched.**

Short version: the markers **cannot** move any planning-relevant geometry (parts,
pickup poses, mold pockets, fixture Z height, fixture XY envelope). The only thing
they genuinely compete for is **slab-rim real estate with the mounting screws**,
and that contest is resolved by a fixed priority order.

---

## 1. Order of operations (the `aruco` branch of `run_fixture_gen`)

| # | Step | Touches |
|---|------|---------|
| 1 | `generate_fixture` | carves parts + gripper pass-through channels → raw board (~15 × 25 cm for `plumbers_block`) |
| 2 | `widen_fixture_rim_for_markers(cap_x)` | unions a slab-thick band onto the **−X / +X** edges only, `z ≤ BOTTOM_THICKNESS`, up to (never past) the footprint cap |
| 3 | `slab_hole_corners` | 4 outer points of the `SCREW_PITCH` lattice, from the **current** bbox |
| 4 | `add_aruco_markers_to_fixture(screw_keepout_centers=corners)` | slices slab + island, packs marker tiles into the leftover bare perimeter, recesses the 3-material inlay |
| 5 | `plan_slab_screw_holes` | rim ring of the lattice, minus pockets / islands / marker footprints |
| 6 | `drill_slab_screw_holes` | plain through-bores in `fixture_mesh` **and** `body_mesh` |

Everything the markers do happens **after** 2-D part packing and the pickup-pose
solve (steps done earlier in `run_fixture_gen`). They only ever *subtract* a
shallow recess from the already-final slab top.

---

## 2. Priority order for slab-top space

When two things want the same patch of slab, the earlier one wins:

```
forced corner screw holes  >  carved mold islands  >  ArUco marker tiles  >  opportunistic rim screw holes
```

* **Corner screw holes vs. markers** — the 4 lattice corners are passed into the
  marker packer as `screw_keepout_centers`; every marker tile is kept
  `SCREW_KEEPOUT` (1.0 cm) clear of them (`usable.difference(Point(c).buffer(...))`).
  The clamp corners are therefore guaranteed and the markers yield.
* **Mold islands vs. markers** — `usable = slab.buffer(-STRIP_MARGIN) −
  island.buffer(ISLAND_CLEARANCE)`. Markers are packed only where the slice at
  `z = slab_top + 0.15` (the carved pocket walls) is `ISLAND_CLEARANCE` (0.2 cm)
  away. A busier assembly with big pockets simply leaves a thinner strip → the
  marker is shrunk (`size_bbox` sweep, biggest-first, 1.2 cm floor) or, below
  `MARKERS_MIN` (2) tiles, the run fails `no_fit`. The islands never move. At most
  `MARKERS_MAX` (6) tiles are kept.
* **Markers vs. opportunistic rim screws** — resolved in the *other* direction:
  `plan_slab_screw_holes` removes every lattice point whose bore would fall within
  `HOLE_MARKER_CLR` (0.7 cm) of a marker's **`white_footprint_cm`** (the recessed
  pocket incl. the white border — not just the black square). A dense marker row
  along the −X / +X edge therefore deletes those rim screw candidates. The 4
  corners are forced back in regardless.

The **−Y (robot-facing) edge is never given to markers** — `_pack` only walks the
−X, +X and +Y strips. The descending-gripper approach corridor and the −Y clamp
edge stay fully available to screws.

---

## 3. What is provably NOT displaced

All asserted in code, every run:

| Quantity | Guard |
|---|---|
| Per-part pickup poses (`pickup.json`) | `json.dumps(pose_pickup) == pickup_before` in `run_fixture_gen` |
| Fixture XY bounding box | `np.allclose(fixture_mesh.bounds, bounds_before)` (caller) **and** `np.allclose(body_mesh.bounds, bounds0)` (inside `add_aruco_markers_to_fixture`) |
| Fixture Z height | the inlay is a recess only (`top_z − INLAY_DEPTH … top_z`); no step ever raises a vertex |
| Mold pockets / islands / part reliefs | carved in step 1; markers only read them as a keep-out |
| Solid volume | `vol(body) + vol(white) + vol(black) == vol(fixture.obj)` (< 1e-2 cm³) — the split is exact, and the rim screws are drilled equally into `fixture_mesh` and `body_mesh` so it survives drilling |
| KUKA table footprint | `get_fixture_blocking_size` + `require_support_bounds_on_table` after the markers |

The rim **widening** (step 2) is the *only* proactive change to the board outline,
it is a distinct capped step that runs *before* any marker geometry, and it edits
the slab layer only. The marker inlay that follows it changes nothing outside its
own recesses.

---

## 4. Consequences of the 3-material split (base skeleton / white / black)

Splitting the inlay into a printed **white border + white code modules** and a
**black fill** enlarged the cut-out per marker from *"the black modules only"* to
*"the full tile"* (`marker_size + 2 · white_margin`, where
`white_margin = max(MARKER_WHITE_BORDER_CM, one quiet-zone module)`):

* **No envelope effect.** `_pack_strip` already validates that the whole tile
  (marker + quiet zone) sits inside `usable` before a marker is placed, so the
  larger pocket is still `STRIP_MARGIN` (0.1 cm) from the slab edge and
  `ISLAND_CLEARANCE` (0.2 cm) from any pocket. Bounds asserts still pass.
* **Thinner rim wall.** On the extreme −X / +X edge the recess can now leave a
  ~1 mm-wide × 2.5 mm-tall lip of skeleton material. It prints, but if a sample
  shows a weak edge, raise `STRIP_MARGIN` to ~0.2 cm (costs a hair of marker
  size) — it does **not** require more footprint.
* **Slightly fewer rim screws near markers.** Screw keep-out is now measured from
  `white_footprint_cm`, not the black square, so a lattice point that used to
  squeak in beside a marker's quiet zone is now suppressed. Intended: no bolt head
  should land on recessed white filament.
* **Base skeleton colour is now free.** The quiet zone is real white filament, so
  the skeleton no longer has to be printed white/light for detection to work.

---

## 5. If you need more markers / bigger markers

The board is **capped at 6** markers, and the sweep prefers a bigger marker over a
more-numerous board (down to 2). Count and size are otherwise strip-limited, and
the strip is whatever is left after parts, gripper channels and islands. Options,
cheapest first:

1. Raise `--marker-max-footprint` toward `30 30` (more bare −X/+X rim).
2. Reduce `PART_GAP` or the gripper mould offsets (frees strip on all edges).
3. Accept `status: markers_small` (down to a 12 mm marker) and re-check detection
   range at the camera working distance.
4. A bolt-on marker plate outside the modelled table — out of scope here.
