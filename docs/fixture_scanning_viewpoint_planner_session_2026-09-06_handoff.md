# Fixture-scanning viewpoint planner — 2026-09-06 session handoff

Implements [`fixture_scanning_viewpoint_planner_implementation_plan.md`](fixture_scanning_viewpoint_planner_implementation_plan.md)
(Phases 0–4). This handoff records what was built, what a first mock-`move_group` run
found, the fixes applied in response, and what still needs a supervised session.

Related: [`live_fixture_relocation_moveit_preview.md`](live_fixture_relocation_moveit_preview.md),
[`live_fixture_relocation_session_2026-09-05_handoff.md`](live_fixture_relocation_session_2026-09-05_handoff.md).

---

## 1. What exists

New host-side package **`~/fixture-relocation-scan/fixture_scan/`** (21 modules, ~2000 LOC),
the spec §5 structure:

```
config.py  robot_defs.py  geometry.py  move_group_client.py
sampling.py  marker_visibility.py  orientation.py  tcp_conversion.py
workspace_filter.py  viewpoint_scoring.py  ik_filter.py
viewpoint_selection.py  viewpoint_ordering.py  trajectory_planning.py
inputs.py  candidate.py  pipeline.py  scan_program.py
run_viewpoint_planner.py  visualization.py  __init__.py
```

Tests (`~/fixture-relocation-scan/tests/`, plain scripts, `fabrica-kuka-pdz8` env):
`test_fixture_scan_geometry.py` (6), `test_fixture_scan_selection_ordering.py` (4),
`test_fixture_scan_scan_program.py` (1) — **11 green**.

Integration is **additive**:
- `tools/plan_and_display.py --scan-program P.json` animates a program (no `move_group`).
- `fixture_relocation_scan/scan_fixture.py --scan-program P.json` executes its
  trajectories instead of the half-circle orbit.
- Old paths are untouched when the flag is absent.
- `arm_planner.py` now re-imports `_ARM` / `_T_EE_TCP` from `fixture_scan/robot_defs.py`
  (literal fallback kept).

**CHOMP** was already loaded by default on this stack (`MoveItConfigsBuilder` auto-loads
`moveit_configs_utils`' `chomp_planning.yaml`; plugin `.so` installed). A tunable local
`lbr_dual_arm_moveit_config/config/chomp_planning.yaml` was added (src + symlinked into
`install/share`) — relaunch `move_group` only if you edit it.

## 2. Verified this session

- All 11 offline tests.
- `run_viewpoint_planner.py --arm hold|move --geometry-only` — full sample → visibility →
  workspace → tcp_floor → score funnel.
- Full Phases 1–4 wiring end-to-end with a stub `MoveGroupClient` (→ diverse selection,
  ordering, `scan_program.json` build + reload).
- **First mock-`move_group` run** (user, Terminal D): reached IK + selection + ordering,
  then trajectory generation exhausted its reselects. Findings + fixes below.

## 3. Mock-run findings and the fixes applied

### 3a. `q_current` / the funnel

Mock run: `q_current` (hold) = `[35, 25, 0, -40, 0, 60, 0]` deg; idle arm parked at
`motion.pkl` waypoint `[0, 11.5, 0, -91.7, 0, 76.9, 0]` deg. IK: **79/92 candidates
feasible, mean 3.22 distinct branches/candidate** (min 0, max 5) → U5 is not a concern,
no `trac_ik` needed.

### 3b. TCP dips below the fingertip floor — the sampler places CAMERA positions

Trajectory generation kept failing the `min_tcp_z` floor with messages like
`straight-line clear of collision but waypoint TCP z=0.167 m < 0.190` and
`CHOMP output violates the min_tcp_z floor (z=0.187 m < 0.190)`.

Root cause: **`sampling.py` samples the CAMERA position** (`p_i = c_F + r·d`), and on this
rig the wrist camera sits ~**0.09 m in front of the pdz gripper TCP** along the tool axis
(`T_flange_cam` t ≈ `[-0.049, 0, 0.0615]`, `T_EE_TCP` = +0.1355 m along flange Z →
camera-to-TCP ≈ 0.074–0.09 m). The spec's nominal radius `[0.10, 0.40]` m is a
camera radius; a camera 0.10–0.20 m from the fixture drives the TCP/fingertip *through the
table* (measured: median sampled TCP z ≈ 0.05 m, min −0.045 m). Phase 1 also had **no
TCP-z gate** — the guard `arm_planner` always applied — so these unusable viewpoints
survived to trajectory planning and only failed there.

Fixes:
- **Added a Phase-1 TCP-z gate** (`workspace_filter.tcp_above_floor`, reject stage
  `tcp_floor`). Low viewpoints die up front.
- **Raised the floor +0.09 m** per the camera↔TCP offset (user's call):
  `MIN_TCP_Z_M` 0.19 → **0.28**, `MIN_TCP_Z_INTERIOR_M` 0.175 → **0.265**.
- **Widened the sampler** so the TCP clears the raised floor: radius **`[0.30, 0.65]` m**,
  elevation **`[35°, 82°]`**, marker px thresholds lowered to the achievable standoff
  (`MARKER_GOOD_PROJECTED_PX` 60 → 28).
- Split the floor: endpoints/viewpoints at `MIN_TCP_Z_M`, interior path waypoints
  (transient joint-lerp / CHOMP dips) at `MIN_TCP_Z_INTERIOR_M`. Lead-in start (measured
  `q_current`) is warn-not-fail.
- CHOMP goal joint tolerance 1e-3 → 0.01 rad, attempts 4 → 6.
- `plan_segments` now logs the FK link it checks (`lbr_*_pdz_gripper_tcp`) and a
  planned-vs-FK TCP-z sanity line for viewpoint 0, so the next run can confirm the floor
  check is on the TCP and not the camera.

Funnel after retune (hold / move): 200 → 0 visibility · 114/115 workspace · 58/58
tcp_floor rejected → **28 / 27 scored survivors** (M median ≈ 0.6). Enough to select 8.

**Not yet fixed — the deeper cause:** there is **no table / fixture collision object in
the planning scene**, so neither `/check_state_validity` nor CHOMP knows the table is
there — CHOMP has no floor awareness and will still produce sub-floor paths that only the
explicit FK check catches. The +0.09 m floor bump + wider sampler is a stopgap. Adding a
table box to the planning scene (and then reverting the floor toward 0.19 / 0.175) is the
right fix; see §5.

### 3c. Robot "spun ~360° around its base" — joint weighting reverted to uniform

D5's per-joint "mobility multipliers" set A1 (base yaw) cost weight to **0.10** —
effectively free — so `ik_filter`'s branch pick (`argmin ‖q − q_seed‖_W`) and
`viewpoint_ordering`'s 2-opt happily swung the base joint through huge arcs between
viewpoints.

Fix: **`JOINT_MOBILITY = np.ones(7)`** → `W_COST` uniform → `weighted_joint_norm` is now
plain Euclidean joint distance. The D5 vector `[10,5,1,1,1,3,5]` is kept commented in
`config.py` for a one-line re-enable if a later run shows uniform weighting
over-penalises the wrist.

### 3d. Sampling centre — confirmed it IS the fixture, not the base

`sampling.sample_candidates(fixture_center, …)` builds `camera_position = c_F + r·d`;
`pipeline` passes `fixture.fixture_center_base` = the **mean of the marker centres in the
arm base frame** (`inputs.load_fixture` → `np.mean([m.center_base …])`). For
`plumbers_block_new_3` hold that is ≈ `[0.55, 0.42, −0.02]` m in `lbr_one_link_0`. The
sphere is centred on the fixture. The apparent "circling the base" was 3c (free A1), not a
mis-centred sphere — but note the fixture centre is **0.69 m from the arm base**, so the
0.75 m base-distance filter already removes most of the far hemisphere (114/200
workspace-rejected); the reachable viewpoint set is effectively the arm's own side.

### 3e. `--rviz` and the debug viz

`--rviz` **publishes topics only** — it does not launch RViz. On the failed run the
planner raised before publishing anything. Fixed:
- `pipeline.run_full_plan` no longer raises on a trajectory failure — it returns the
  partial result with `trajectory_error` set.
- `run_viewpoint_planner` publishes the debug MarkerArray + DisplayTrajectory **before**
  it can exit; on trajectory failure it prints the report, writes no program, exits 1,
  markers stay up.
- `visualization.py` publishers are now `TRANSIENT_LOCAL` (latched) so a late RViz picks
  them up; the node is kept alive ~2 s after publishing.

## 4. Command pipeline to inspect the motion (mock, four terminals)

```bash
# --- Terminal A: mock robot (RSP + fake controllers + /joint_states) ---
source /opt/ros/humble/setup.bash && source ~/franka_ros2_ws/install/setup.bash
ros2 launch lbr_dual_arm_bringup mock.launch.py

# --- Terminal B: namespaced move_group (IK / validity / FK / CHOMP) ---
source /opt/ros/humble/setup.bash && source ~/franka_ros2_ws/install/setup.bash
ros2 launch lbr_dual_arm_pdz_bringup move_group_ns.launch.py mode:=mock
#   wait for "You can start planning now!"
#   check: ros2 param get /lbr_dual_arm/move_group planning_pipelines   -> includes 'chomp'

# --- Terminal C: RViz ---
source /opt/ros/humble/setup.bash && source ~/franka_ros2_ws/install/setup.bash
ros2 launch lbr_dual_arm_moveit_config moveit_rviz.launch.py
#   then: Add -> By topic -> /lbr_dual_arm/fixture_scan/debug_markers -> MarkerArray

# --- Terminal D: run the planner ---
source ~/miniconda3/etc/profile.d/conda.sh && conda activate fabrica-kuka-pdz8
source /opt/ros/humble/setup.bash && source ~/franka_ros2_ws/install/setup.bash
cd ~/fixture-relocation-scan
python3 -m fixture_scan.run_viewpoint_planner --arm hold --out scan_program_hold.json --rviz
#   -> scan_program_hold.json + funnel/IK/selection/ordering/segment-tier printout
#   -> MarkerArray: grey=all samples, red=visibility-rej, orange=workspace-rej,
#      blue=IK-feasible, green=selected (index + m<marker id> label + view-dir arrow)
#   -> DisplayTrajectory on /lbr_dual_arm/display_planned_path (RViz "Planned Path")

# re-animate later without re-planning (needs only Terminals A + C):
python3 tools/plan_and_display.py --scan-program scan_program_hold.json

# other arm:
python3 -m fixture_scan.run_viewpoint_planner --arm move --out scan_program_move.json --rviz
```

Geometry only (no ROS at all, just the conda env):

```bash
python3 -m fixture_scan.run_viewpoint_planner --arm hold --geometry-only
```

## 5. Open items / next steps

| # | Item | Notes |
|---|---|---|
| 1 | **Clean full mock run** | Confirm `run_viewpoint_planner --arm hold` produces a program end-to-end; watch the `plan_segments` sanity line (planned vs FK TCP z for viewpoint 0) — if they diverge, the FK link is wrong. **§7 fixes are in — this is now the gating test.** |
| 2 | ~~Table collision object~~ | **DONE (§7)** — `publish_mock_scene_objects.py` (table + `mock_box`) wired into `move_group_ns.launch.py` for `mode:=mock`; the estimated fixture box is added at run time by `fixture_scan/scene_publisher.py`. `MIN_TCP_Z_M` / `_INTERIOR_M` reverted to 0.19 / 0.175. |
| 3 | **Radius / elevation / px re-tune** | NOT done — deferred to a data-driven pass: after the clean mock run (item 1), if the survivor set / marker score M is poor, narrow `RADIUS` `[0.30,0.65] → [0.24,0.50]`, `MIN_ELEVATION_DEG` `35 → ~15`, raise `MARKER_*_PROJECTED_PX` back toward 60 / 14. Offline funnel already improved a lot from the floor revert alone (hold survivors 28 → **60**). |
| 4 | **Verify uniform vs D5 weighting** | If uniform weighting makes wrist joints (A6/A7) thrash, re-enable the commented D5 vector but cap A1's mobility multiplier at ~2 (not 10). |
| 5 | ~~U1 `realsense_2` intrinsics~~ | **Resolved (§7e).** The YAML values are fine as an offline fallback (the two D405 units match to ~1–2 px); a live run now reads each wrist camera's own `color/camera_info` (`run_viewpoint_planner --intrinsics-source auto`, default). |
| 6 | Phase 5 hardware | **Protocol written:** [`fixture_scanning_viewpoint_planner_test_protocol.md`](fixture_scanning_viewpoint_planner_test_protocol.md) — phased/gated, park idle arm → `run_viewpoint_planner --arm hold` (host) → preview in RViz → stage `scan_program_hold.json` into the container → `scan_fixture.py --arm hold --scan-program …` → repeat `--arm move` → `--both` → `fixture_pose_correction.json` → hand to `live_fixture_relocation_test_protocol.md` Phase 6. |
| 7 | ~~Point-cloud capture — NOT implemented~~ | **DONE (coded + offline-verified 2026-09-06), hardware run pending.** `scan_fixture.py --capture-depth` dwells at each viewpoint and dumps one raw depth `.npz` to `<arm>_depth_capture/`; host-side `tools/build_scan_cloud.py` reconstructs `hold`/`move`/`both_pointcloud.ply` offline. Diagnostic only — nothing downstream reads the clouds. Design + status: [`fixture_scan_depth_capture_plan.md`](fixture_scan_depth_capture_plan.md); session handoff: [`fixture_scan_depth_capture_session_2026-09-06_handoff.md`](fixture_scan_depth_capture_session_2026-09-06_handoff.md). Wired into the test protocol Phases 2 / 6-7 / 8b. |

## 6. Config knobs touched this session (`fixture_scan/config.py`)

| Key | Was | Now | Why |
|---|---|---|---|
| `RADIUS_MIN_M` / `RADIUS_MAX_M` | 0.10 / 0.40 | **0.30 / 0.65** | camera radii; left wide pending the §7-item-3 funnel re-tune |
| `MIN_ELEVATION_DEG` / `MAX_ELEVATION_DEG` | 8 / 82 | **35 / 82** | rides with the wide radius band; revisit together |
| `MIN_TCP_Z_M` | 0.19 → 0.28 | **0.19** (reverted §7) | Phase-1 `tcp_above_floor` gate already converts camera→constrained-TCP; +0.09 m double-counted the offset |
| `MIN_TCP_Z_INTERIOR_M` | (new) 0.175 → 0.265 | **0.175** (reverted §7) | same |
| `MARKER_GOOD_PROJECTED_PX` | 60 | **28** | markers project ~20–25 px at this standoff (revisit with item 3) |
| `MARKER_MIN_PROJECTED_PX` | 14 | **8** | ditto |
| `JOINT_MOBILITY` | `[10,5,1,1,1,3,5]` | **`ones(7)`** | D5's free A1 spun the base; reverted to uniform |
| `CHOMP_GOAL_JOINT_TOL_RAD` | (was 1e-3 inline) | **0.01** | let CHOMP's smoothing settle |
| `CHOMP_PLANNING_ATTEMPTS` | 4 | **6** | — |
| `PUBLISH_FIXTURE_BOX` (`FIXTURE_SCAN_PUBLISH_FIXTURE_BOX`) | (2026-09-10) | `False` | publish the fixture collision box? OFF — parts sit inside its footprint so it collides every pickup; pipeline REMOVEs a stale one. `=1` restores it. |
| `FIXTURE_BOX_ID` / `FIXTURE_BOX_SIZE_M` / `TABLE_TOP_Z_M` | (new §7) | `"fixture_scan_fixture"` / `(0.30,0.30,0.10)` / `-0.025` | static fixture collision box (scene_publisher.py), gated by `PUBLISH_FIXTURE_BOX` |

Nothing here needs a `move_group` restart (all client-side) **except** the launch wiring in §7,
which changes `move_group_ns.launch.py`.

---

## 7. Follow-up (same day): collision scene + `base_link` port

Decisions from the review that produced this: use `mock_scene_objects.yaml` only (the
Masterthesis-vision `publish_camera_scene_objects.py` is buggy — left untouched, and it
targets bare `/planning_scene` so it never reached the namespaced move_group anyway);
the `MIN_TCP_Z` revert is because the Phase-1 gate is already correct, not because CHOMP
became floor-aware; `mock_box` stays (it's a real extra camera on top of the fixture);
add the fixture statically from the initial estimate only (no live update — future work);
port the planner's geometry to `base_link` rather than a per-arm frame.

### 7a. `base_link` port (`fixture_scan/`)

Everything the planner reasons about geometrically is now in **`robot_defs.PLANNING_FRAME`
= `base_link`** (the dual-arm URDF root, move_group's planning frame, and the frame
`mock_scene_objects.yaml` + `moveit.rviz` already use). `base_link → lbr_{one,two}_link_0`
is a **pure ±0.42 m Y-translation** (no rotation, no z offset — `lbr_dual_arm.xacro`
`lbr_{one,two}_base_joint`), so a point's **z is identical** in either frame — the
`MIN_TCP_Z` floor was always table-consistent.

- `robot_defs.py` — new `PLANNING_FRAME`, `arm_base_origin_in_planning(role)`,
  `T_planning_from_arm_base(role)`.
- `inputs.load_fixture` — shifts `T_base_board` / marker corners / centre into `base_link`;
  `FixtureInputs.base_frame` is now `"base_link"`.
- `workspace_filter` — `tcp_base_distance` / `within_workspace` take `role` and subtract
  the arm link_0 origin (the §4 base-distance gate; z-floor unchanged).
- `move_group_client` — IK `pose_stamped`, FK `header`, CHOMP `workspace_parameters` all
  stamped `PLANNING_FRAME`; added a `.node` property.
- `pipeline` — updated call sites; calls `scene_publisher.publish_fixture_box` before IK.
- `visualization` — `publish_display_trajectory` header → `PLANNING_FRAME` (joint-space,
  cosmetic). `build_marker_array` picks the frame up from `fixture.base_frame`.
- `scan_program.py` — new `meta.planning_frame`; `tcp_pose_base` is diagnostic-only
  (`scan_fixture.py --scan-program` replays the joint `trajectory`, never the pose, so the
  container side is unaffected). `tools/plan_and_display.py` left as-is (joint-space).
- tests — `test_fixture_scan_geometry.py` marker-position + base-distance asserts fixed
  for `base_link`. **All 11 offline tests green.**

### 7b. Collision scene

- **`lbr_dual_arm_pdz_bringup/launch/move_group_ns.launch.py`** — for `mode:=mock`, starts
  `lbr_dual_arm_bringup/scripts/publish_mock_scene_objects.py` with
  `--ros-args -r __ns:=/lbr_dual_arm` (plain script, doesn't inherit `PushRosNamespace` —
  same pattern as `lbr_dual_arm_bringup/launch/move_group.launch.py`). Base scene only
  (`table` + `mock_box`); no per-plan `mock_scene_objects_<plan>.yaml`.
- **`fixture_scan/scene_publisher.py`** (new) — `publish_fixture_box(mg_client,
  fixture_center)` ADDs an axis-aligned **0.30 × 0.30 × 0.10 m** box, `id
  "fixture_scan_fixture"`, footprint centred on the initial fixture-centre estimate,
  **bottom face on the table** (`z_center = TABLE_TOP_Z_M + 0.05 = 0.025` in `base_link`),
  via `/lbr_dual_arm/apply_planning_scene`. Non-fatal on failure (the FK TCP-z floor still
  guards). **Not updated mid-run — future work.**

- **`lbr_dual_arm_bringup/launch/mock.launch.py`** — **removed** the `ExecuteProcess` that
  started Masterthesis-vision's `publish_camera_scene_objects.py` (ZED meshes on the bare
  global `/planning_scene`). It never reached the namespaced move_group and the script is
  known-buggy; the mock scene's static obstacles now come only from
  `publish_mock_scene_objects.py`. Unused `MASTERTHESIS_VISION_DIR` / `ExecuteProcess`
  import dropped.

### 7c. Command-pipeline change

Terminal B (`move_group_ns.launch.py mode:=mock`) now also brings up the mock-scene
publisher — no separate terminal needed. In RViz add a **PlanningScene** display on
`/lbr_dual_arm/monitored_planning_scene` to confirm `table` + `mock_box` +
`fixture_scan_fixture` are present before trusting a run.

### 7d. Offline funnel after the floor revert (no radius re-tune yet)

`run_viewpoint_planner --arm hold --geometry-only`: sampled 200 → 0 visibility ·
114 workspace · **26 tcp_floor** (was 58) → **60 scored survivors** (was 28); top
viewpoint M = 1.0, px ≈ 35. `--arm move`: 58 survivors.

### 7e. Live camera intrinsics

`config/camera_intrinsics_realsense.yaml` is now the **offline / mock fallback only**.
`run_viewpoint_planner` gained `--intrinsics-source {auto,camera_info,yaml}` (default
**`auto`**): the non-`--geometry-only` path subscribes to the scanning arm's wrist camera
`color/camera_info` (`/realsense_1|2/camera/color/camera_info`, reusing
`fixture_relocation_scan.fixture_tracker.CAMERA_TOPICS`) and uses those K/size directly;
`auto` falls back to the YAML with a warning if nothing is publishing, `camera_info`
hard-errors. New `inputs.load_intrinsics_live` / `intrinsics_from_camera_info`;
`scan_program.json` records `meta.intrinsics_source`. So the two D405 units' ~1–2 px
`(cx, cy)` difference is handled live and `realsense_2`'s YAML block no longer needs
recapturing (`_pending` marker removed).

### 7f. Play the trajectory through move_group (`--execute`)

`run_viewpoint_planner` gained `--execute` (+ `--execute-time-step`, default 0.1 s):
after planning it concatenates the segment paths (`trajectory_planning.concat_segment_paths`,
drops the repeated join waypoints) and sends them to `/lbr_dual_arm/execute_trajectory`
(`MoveGroupClient.execute_path` → `moveit_msgs/ExecuteTrajectory`), so the arm actually
moves — mock: RViz animates the real robot state; hardware: **real motion**. Independent of
`--rviz` (which still only publishes the `DisplayTrajectory` preview). New
`MoveGroupClient._exec` / `_ensure_exec_action` / `execute_path`. Offline test
`test_concat_segment_paths_dedups_joins` (12 offline checks green).

### 7g. Point-cloud scanning — status: implemented later the same day (offline-verified)

At the time this section was written it was NOT implemented. It now is — see
[`fixture_scan_depth_capture_session_2026-09-06_handoff.md`](fixture_scan_depth_capture_session_2026-09-06_handoff.md).
Summary: `ArucoFixtureTracker(subscribe_depth=True)` now subscribes the aligned-depth
topic; `scan_fixture.py --capture-depth` (new) dwells `--dwell-s` at each viewpoint (both
the scan-program and orbit branches) and writes `<arm>_depth_capture/frame_NNN.npz` +
`manifest.json` — **no processing container-side**, the old dead `backproject_depth` was
deleted. Host-side `tools/build_scan_cloud.py` (new): drop invalid + z-clip → pinhole
backproject → uniform downsample → arm base frame → per-arm concat → voxel downsample →
`hold_pointcloud.ply` / `move_pointcloud.ply` / `both_pointcloud.ply`. Diagnostic only;
`fixture_pose_correction.json` is unchanged and still the sole real deliverable.

### 7h. Live hardware test protocol

New: [`fixture_scanning_viewpoint_planner_test_protocol.md`](fixture_scanning_viewpoint_planner_test_protocol.md)
— phased/gated, mirrors `live_fixture_relocation_test_protocol.md`'s style and reuses its
Phase 6+ (patch the plan) unchanged. Covers pre-flight, camera pipeline, namespaced
move_group on hardware, program generation + RViz preview, the scan run, both arms, and the
`--both` combine. Since updated (§7g follow-up) to run the scan with `--capture-depth` and
added Phase 8b (host-side `build_scan_cloud.py` → the 3 inspection PLYs).

## 8. Follow-up (2026-09-06 pm): one planning path for host + hardware

The live test had used `scan_fixture.py` with **no** `--scan-program` — the ad-hoc
half-circle orbit (empty planning scene, no IK pre-filter), which aborted on the first
near-singular centre viewpoint. Fixed by making the tested pipeline the only path:

- **Static scene now planner-published.** `fixture_scan/scene_publisher.py::publish_static_scene`
  pushes `table` + `mock_box` (from `fixture_scan/mock_scene_objects.yaml`, a vendored copy
  of `lbr_dual_arm_bringup/config/mock_scene_objects.yaml`) via `/lbr_dual_arm/apply_planning_scene`,
  called from `pipeline.run_full_plan` right before `publish_fixture_box`. Idempotent `ADD`
  by id, so `mode:=mock` (where `publish_mock_scene_objects.py` also publishes them) is
  unaffected; `mode:=hardware` now gets the same collision world. **The old "hardware
  planning scene has no table/`mock_box`" known gap is closed** — but `mock_box` is now a
  real hardware obstacle, so its footprint must match the plumber's-block workpiece on the
  table (verify in RViz).
- **Shared planning core.** New `fixture_scan/plan_scan.py::plan_scan_program()` is the
  fixture-inputs → scan-program pipeline, extracted verbatim from `run_viewpoint_planner`
  (which is now a thin CLI wrapper — argparse, funnel prints, `--rviz`, `write_program`,
  `--execute`). `scan_program.py` split `program_from_dict()` out of `load_program()`.
- **`scan_fixture.py --plan-viewpoints`.** Runs `plan_scan_program` in-process in the
  container after the idle-arm park (from the measured scanning-arm state), then feeds the
  result straight into the existing per-viewpoint executor. Mutually exclusive with
  `--scan-program`; also added `--intrinsics-yaml` / `--intrinsics-source` / `--plan` for
  parity with the host CLI. **The ad-hoc orbit path (`half_circle_waypoints` /
  `solve_look_at_flange_pose` / `plan_to_flange_pose` loop) is deleted;** the modules
  themselves stay (still used by their tests). `tools/plan_and_display.py` reduced to its
  `--scan-program` animation mode.
- **New offline tests:** `tests/test_fixture_scan_static_scene.py` (vendored YAML parses,
  has `table`+`mock_box`, matches the bringup copy when present),
  `tests/test_fixture_scan_scan_program.py::test_program_from_dict_matches_load_program`.
  Funnels unchanged (hold 60 / move 58).
- **Open risk:** in-process planning from the container needs the namespaced move_group
  services reachable over DDS from inside `vision` — added to the test protocol's Phase 3
  checks; the host two-step (`run_viewpoint_planner` → `--scan-program`) is the fallback.
