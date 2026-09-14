# Fixture-scanning viewpoint planner — implementation plan

Turns the ad-hoc half-circle orbit (`half_circle_waypoints` → `look_at` → `ArmPlanner`
RRTConnect) into a proper viewpoint planner: hemisphere sampling → marker-visibility
filtering → IK feasibility → diverse viewpoint selection → execution-order optimisation →
tiered collision-free trajectory generation. Spec basis: `~/Desktop/fixture_scanning_viewpoint_planner.md`
(the 13-section design). This doc records how that spec is adapted to this rig and the
decisions taken in the 2026-09-06 planning session.

Related: [`live_fixture_relocation_moveit_preview.md`](live_fixture_relocation_moveit_preview.md),
[`live_fixture_relocation_sim_quickstart.md`](live_fixture_relocation_sim_quickstart.md)
(its "wild joint-space motions" known issue is what this resolves),
[`live_fixture_relocation_session_2026-09-05_handoff.md`](live_fixture_relocation_session_2026-09-05_handoff.md) §4.

---

## 1. Decisions taken (2026-09-06 session)

| # | Decision | Consequence |
|---|---|---|
| D1 | **Sequential single-arm scanning.** Each arm scans the *whole* fixture on its own, one after the other — not a simultaneous dual-arm split. | The "don't reach over the fixture into the other arm's half" rule is dropped. Full upper-hemisphere sampling (spec §1) is now exactly right, no arc restriction. The non-scanning arm is parked at `first_joint_waypoint(motion_pkl, idle_role)` (same config `park_other_arm` already uses) and enters the collision model as a static obstacle. |
| D2 | **Viewpoint planner + trajectory generation run host-side** in the `fabrica-kuka-pdz8` conda env (where `tools/plan_and_display.py` already runs), talking to the host namespaced `move_group` directly. | The planner is pure kinematics + pinhole projection — no `cv2`/`open3d`, no marker *detection*. Keeps the ~1000 IK/collision round-trips off the fragile container UDP-only DDS bridge. The `vision` container keeps only what needs it: drive-to-config + ArUco capture. |
| D3 | **Handoff by file.** The planner emits `scan_program.json` (ordered viewpoints + joint configs + trajectory segments). Container's `scan_fixture.py` loads it (staged via `docker cp`, like `motion.pkl`) and executes + captures. | Minimal refactor: the working container execution/capture path (handoff §3) is untouched; only its *waypoint source* changes. |
| D4 | **Tiered trajectory generation**, not STOMP-always: (1) straight-line joint interp + dense collision check → accept; (2) on collision, CHOMP deform from the straight-line seed; (3) on CHOMP failure, reselect/reorder the viewpoint (bounded, §7). **CHOMP is wired in from the start** (2026-09-06 decision) — a `chomp` planning pipeline is added to `lbr_dual_arm_moveit_config` and `move_group` is relaunched once. | `stomp_moveit` is **not** available on this Humble / MoveIt 2.5.9 stack and isn't a packaged binary. **CHOMP is installed** (`libmoveit_chomp_planner_plugin.so`) and fills the identical role. Runtime: tier 1 handles almost every segment in ms; CHOMP only fires on the rare colliding segment. Planner time is in the noise vs retimed execution anyway. |
| D5 | **Per-joint weighting** `W = diag(w₁…w₇)` applied everywhere a joint-space norm appears (IK branch pick §6, ordering §8, CHOMP smoothness §9). **Confirmed 2026-09-06** as *mobility multipliers* (how freely a joint may move), cheapest→dearest: A1 10×, A7 5×, A2 5×, A6 3×, A3=A4=A5 1× (baseline). Cost weight is the inverse → `W_cost = [0.10, 0.20, 1.00, 1.00, 1.00, 0.33, 0.20]` for `[A1..A7]`, i.e. `‖Δq‖_W = sqrt(Σ W_cost,i · Δqᵢ²)`. Planner absorbs reorientation with base yaw (A1) + tool roll (A7), then A2, then A6, and fights hardest against shoulder/elbow/wrist-pitch (A3–A5). | Single config constant (`fixture_scan/config.py: JOINT_MOBILITY = [10,5,1,1,1,3,5]`, `W_COST = 1/JOINT_MOBILITY`); trivial to retune, no `move_group` restart needed (weights are client-side). |
| D6 | **Open-loop from the nominal fixture pose.** Fixture pose is a static planner input; the full scan program is pre-computed once. | See "Out of scope" — perception-in-the-loop is future work. |

---

## 2. Out of scope (future work — NOT in this plan)

- **Mid-orbit fixture-pose refinement + replan.** *Caveat carried from the design review:* this
  plan assumes the scan is open-loop from the nominal fixture pose — which is how the spec reads
  (fixture pose is a static input). If you later want mid-orbit pose refinement + replan, the
  planner still runs host-side; only the pose input gets pushed to it between segments. Not
  implemented here.
- **Moving trajectory *execution* host-side** (container reduced to a pure capture service). D3
  keeps execution in the container.
- **Point-cloud / depth backprojection** — already unbuilt, unrelated to viewpoint planning.
- **`trac_ik` / `bio_ik` plugin swap** — the KDL N-seed loop (§Phase 2) is the baseline; a better
  IK plugin is an optional later upgrade (needs a `move_group` relaunch).
- **Backporting `stomp_moveit`** — CHOMP is the optimiser on this stack (D4).

---

## 3. Which current problems this solves

| Problem (design-review analysis) | Resolved by | How |
|---|---|---|
| **Redundant-DOF branch hopping** — goal IK unseeded, elbow flips between viewpoints, small Cartesian step → large joint step | Phase 2, `ik_filter.py` | N-seed IK per candidate, keep all collision-free solutions, pick `q* = argmin ‖q − q_seed‖_W`; first seed = `q_current`, later seeds = previously selected config. This *is* the "seeded/consistent IK across the orbit" fix from handoff §4. |
| **No joint-space cost** — RRTConnect is feasibility-only | Phases 2–3 | Every joint-space decision goes through `‖·‖_W`: IK branch pick, execution ordering, CHOMP smoothness. This is where D5's weights live. |
| **No shortcutting on RRTConnect output** | Phase 3 | RRTConnect dropped. Tier-1 straight-line joint interp is already the shortcut; tier-2 CHOMP deforms a straight-line seed and stays near-straight in free space. |
| **Dead-centre orbit waypoints have no IK** (handoff §4 blocker) | Phase 2 | `ik_filter.py` rejects IK-infeasible candidates; `viewpoint_selection.py` picks diverse *feasible* ones — a singular viewpoint is simply never chosen. |
| **Display uses flat `DISPLAY_DT_S`, not the real retiming** | *not addressed here* | Preview-fidelity issue, orthogonal. Real execution still retimes via `jtc_arm_motion._timed_waypoints`; `plan_and_display.py` is repointed (Phase 4) but still animates on a flat dt. |

---

## 4. Inputs and their sources on this rig

| Spec input | Source | Notes |
|---|---|---|
| Fixture frame/pose, centre `c_F` | `logs/kuka_pdz8_cm_aruco/<plan>/fixture/nominal_world_pose.json` | Static planner input (D6). |
| Nominal marker poses, marker dims | `logs/kuka_pdz8_cm_aruco/<plan>/fixture/nominal_world_pose.json` | **Resolved 2026-09-06.** Has full pose (`position_m` + `quaternion_wxyz`) for `board_origin` **and every marker** already expressed in `lbr_one_link_0` / `lbr_two_link_0` — no fixture-native chaining needed. Marker corners: offset each marker origin by `size_m` in the (shared, coplanar) marker plane, or transform `markers.json:opencv.board_obj_points_m` by `T_base_fixture`. Board quat is `Rz(+90°)` for all. |
| Camera intrinsics (fx, fy, cx, cy, W, H, distortion) | `~/fixture-relocation-scan/config/camera_intrinsics_realsense.yaml` | **Resolved 2026-09-06 — committed.** `realsense_1` from runtime `camera_info`: 848×480, fx 436.310, fy 435.649, cx 418.627, cy 236.512. **Use the rectified colour stream** (`.../color/image_rect` + its `camera_info`) so `d = 0` (rectified `K` = raw `K` here: identity `R`, `P[0,3]=0`). `realsense_2` is a placeholder copy — re-capture from its own `camera_info` before trusting the move-arm scan at pixel level. |
| Camera → flange transform | `~/Masterthesis-vision/config/camera_extrinsics_realsense.yaml` (`realsense_1`, `realsense_2`), loaded like `plan_and_display.load_flange_to_camera` | `T_flange_cam` to the **optical** frame (`camera_color_optical_frame`: +Z fwd, +X right, +Y down) — matches the intrinsics frame. Compose with `_T_EE_TCP` (`robot_defs.py`) for cam↔TCP. |
| Current joint config `q_current` | read `/lbr_dual_arm/joint_states` host-side at plan time | The non-scanning arm must already be parked (D1) and the scanning arm at its real start pose when the program is generated. |
| Robot model / joint limits / collision model | host `move_group` (`/lbr_dual_arm/…`): `/compute_ik`, `/check_state_validity`, optional `/move_action` (CHOMP) | `kinematics.yaml`: KDL, `kinematics_solver_timeout: 0.005`. Groups `arm_one` / `arm_two`, tips `lbr_{one,two}_pdz_gripper_tcp`. |

Constants (spec §12, exposed in `fixture_scan/config.py`): ~200 samples; radius ∈ [0.10, 0.40] m;
upper hemisphere; max marker ray angle 30°; marker projected-size + viewing-angle + FOV-margin
thresholds; max TCP–base distance 0.75 m (hard); 5 IK solutions/candidate; 5–10 final viewpoints;
score weights `w_d,w_m,w_a,w_r`; diversity `λ=0.5`, `α=0.8`; joint weight vector `W` (D5);
CHOMP params; RNG seed.

---

## 5. Module structure

New host-side package (spec §10), `~/fixture-relocation-scan/fixture_scan/`:

```
fixture_scan/
    config.py             # all thresholds/weights, W vector (D5), RNG seed
    robot_defs.py         # _ARM, _T_EE_TCP, base frames — single source of truth
                          #   (moved here from arm_planner.py; arm_planner re-imports)
    move_group_client.py  # thin: seeded /compute_ik, /check_state_validity,
                          #   optional CHOMP /move_action. Reuses arm_planner plumbing.
    sampling.py           # §1  spherical sampling (Fibonacci), radius sampled too
    marker_visibility.py  # §2-3 pinhole projection; marker quality M, FOV margin A; hard rejects
    orientation.py        # §2  per-position SO(3) orientation opt (FOV + 30° ray angle;
                          #   min rotation from current cam orientation)
    tcp_conversion.py     # §2  camera pose -> TCP pose
    workspace_filter.py   # §4  ||p_TCP - p_base|| <= 0.75 m hard filter
    viewpoint_scoring.py  # §5  S_i = w_d D + w_m M + w_a A + w_r R  (normalised)
    ik_filter.py          # §6  N-seed IK, joint-limit + collision check, weighted branch pick
    viewpoint_selection.py# §7  greedy farthest-point (λ S_i + (1-λ) Δ_i)
    viewpoint_ordering.py # §8  pairwise C(i,j)=||q_i-q_j||_W, NN init, 2-opt
    trajectory_planning.py# §9  tiered: straight-line -> collision check -> CHOMP -> reselect
    scan_program.py       # assemble + serialise scan_program.json
    visualization.py      # §13 RViz debug (MarkerArray of samples/rejects, DisplayTrajectory)
    run_viewpoint_planner.py  # CLI entry: inputs -> scan_program.json
```

Reused / changed elsewhere:

| File | Change |
|---|---|
| `arm_planner.py` | `_ARM` / `_T_EE_TCP` move to `robot_defs.py` (re-imported). Pose-constraint-goal + RRTConnect path is superseded by `trajectory_planning.py`; the `MoveGroup` action plumbing is factored into `move_group_client.py`. |
| `jtc_arm_motion.py` | **unchanged.** Still the execution layer; `_timed_waypoints` retimes whatever path it is handed (straight-line or CHOMP). |
| `half_circle_waypoints.py` | superseded by `sampling.py` + `viewpoint_selection.py`. Left on disk, no longer called. |
| `look_at_pose.py` | superseded by `orientation.py` (full SO(3), not just look-at). Degenerate-cross fallback logic can be reused. |
| `arm_ik.py` | its N-seed IK idea is absorbed into `ik_filter.py`. Left on disk. |
| `scan_config.py` | orbit-geometry constants superseded by `fixture_scan/config.py`; `ARM_TO_CAM_ID`, `DEFAULT_EXTRINSICS_YAML` still used. |
| `tools/plan_and_display.py` | repointed (Phase 4): load `scan_program.json`, publish the concatenated `DisplayTrajectory`. Keeps "start from current `/joint_states`" + idle-arm-pinned rendering. |
| `fixture_relocation_scan/scan_fixture.py` | (Phase 4) swap waypoint source: load `scan_program.json`, execute each `trajectory` via `jtc_arm_motion.move_arm_to_joints(role, path)`, capture ArUco at each dwell, accumulate, `average_pose()`. Drop `half_circle_waypoints` / `arm_planner` imports. |

`scan_program.json` schema:

```json
{
  "meta": {"arm_role": "hold", "fixture_pose_path": "...", "config_sha": "...",
           "rng_seed": 42, "generated": "2026-09-..T..Z", "q_current": [7]},
  "viewpoints": [
    {"index": 0, "tcp_pose_base": [4,4], "joint_config": [7],
     "trajectory": [[7], ...], "marker_id": 3,
     "debug": {"S": 0.81, "M": 0.7, "A": 0.9, "D": 0.6, "R": 0.95,
               "radius_m": 0.22, "viewing_dir": [3], "ik_seed_dist_W": 0.12,
               "traj_tier": "straight_line"}}
  ]
}
```

---

## 6. Phases

### Phase 0 — scaffolding
- `fixture_scan/` skeleton; `config.py` with every spec-§12 param + `W` + seed.
- `robot_defs.py` (move `_ARM`, `_T_EE_TCP`; `arm_planner` re-imports — verify nothing breaks).
- `move_group_client.py`: seeded `/compute_ik` (concurrent-capable), `/check_state_validity`,
  CHOMP `/move_action`.
- Add the `chomp` pipeline to `lbr_dual_arm_moveit_config` + relaunch `move_group` (done here so
  Phases 2–3 have it); re-apply the gripper-finger ACM diff.
- **Test:** `config` loads; client does an IK + a validity check + a trivial CHOMP joint-goal plan
  against **mock** `move_group` (`mock.launch.py` + `move_group_ns.launch.py mode:=mock`).

### Phase 1 — geometry front-end (no robot)
- `sampling.py` (§1): ~200 upper-hemisphere points about `c_F`, radius ∈ [0.10, 0.40], Fibonacci
  sphere, deterministic from seed.
- `marker_visibility.py` (§2-3): the 4 corners of each marker in the scanning arm's base frame —
  from `nominal_world_pose.json:markers[j].<base>` (origin + shared `Rz(90°)`) offset by
  `size_m/2` in the marker plane — projected through the pinhole model (rectified intrinsics,
  `d = 0`); compute `M` (projected px size, distance, incidence angle) and `A` (FOV margin);
  hard-reject markers outside the image or below the size / margin thresholds.
- `orientation.py` (§2): per position, over **all** markers, solve for a camera orientation in
  full SO(3) with the marker in FOV and the optical axis within 30° of the camera→marker ray,
  minimising rotation from the current camera orientation. Retain the best `(marker, orientation)`.
- `tcp_conversion.py`: camera pose → TCP pose.
- `workspace_filter.py` (§4): `‖p_TCP − p_base‖ ≤ 0.75 m` hard filter.
- `viewpoint_scoring.py` (§5): normalised `S_i`.
- **Test:** run on `plumbers_block_new_3` nominal inputs; assert the sample→visibility→workspace
  →scored funnel produces a sane count; dump spec-§13 items 1–3; eyeball in RViz via
  `visualization.py`.

### Phase 2 — IK feasibility, selection, ordering
- `ik_filter.py` (§6): per candidate (in `S_i`-ranked order so the seed chain follows quality),
  **5 `/compute_ik` calls fired concurrently** (`call_async` on a `ReentrantCallbackGroup` +
  `MultiThreadedExecutor`, one `spin_until_future_complete` on the gather) with randomised seed
  states drawn from the seeded RNG (uniform in joint limits); dedupe near-identical results, keep
  ≤5 distinct; joint-limit + `/check_state_validity` each; keep the candidate if ≥1 is
  collision-free; select `q* = argmin ‖q − q_seed‖_W` (first seed `q_current`, then previous
  selected). **The parked non-scanning arm is pinned in the collision world** at
  `first_joint_waypoint(motion_pkl, idle_role)` (D1) — same mechanism as `arm_planner`'s
  `other_arm_q`. *Caveat:* if `move_group` serialises
  `/compute_ik` internally, client concurrency won't speed it up — the sequential fallback is
  ~5·N calls ≈ 1–2 s total, acceptable; genuine parallelism would need in-process `trac_ik`
  (§7 / out of scope).
- `viewpoint_selection.py` (§7): first = `argmax S_i`; then `argmax [λ S_i + (1−λ) Δ_i]`,
  `Δ_i = α θ_i + (1−α) radial_diff_i`, until 5–10 selected. All terms normalised.
- `viewpoint_ordering.py` (§8): pairwise `C(i,j) = ‖q_i − q_j‖_W`; NN init seeded from whichever
  selected viewpoint is closest to `q_current`; 2-opt improve. No brute force.
- **Test:** nominal inputs → 5–10 diverse feasible viewpoints with joint configs; dump §13 items
  4–8; assert no IK-infeasible viewpoint survives; check angular spread (no clustering).

### Phase 3 — tiered trajectory generation
- (`chomp` pipeline + `move_group` relaunch already done in Phase 0.)
- `trajectory_planning.py` (§9): the **lead-in** segment `q_current → viewpoint[0]` and every
  consecutive pair `(q_i, q_j)`:
  1. straight-line `q(t) = (1−t)q_i + t q_j`, resampled to a fixed joint step;
  2. dense `/check_state_validity` along it → if clean, **accept** (`traj_tier: straight_line`);
  3. else CHOMP `/move_action` (pipeline `chomp`, straight-line seed) → re-check
     (`traj_tier: chomp`);
  4. else signal `viewpoint_ordering` to try the next 2-opt ordering; failing that,
     `viewpoint_selection` swaps the offending viewpoint. **Bounded:** ≤ `MAX_RESELECT` (config,
     default 3) whole-program reselect iterations, then fail with a per-segment report.
- `W` (D5) applied in the tier-1 metric and CHOMP joint smoothness weights.
- Keep the `min_tcp_z_m = 0.19` fingertip-clearance floor as a check on every waypoint of the
  chosen path (not just endpoints).
- **Test:** nominal inputs → collision-free segment per pair; concatenated path published as
  `DisplayTrajectory`, visually smooth in RViz. Measure per-joint travel: confirm A1/A7 carry the
  motion and A3–A5 stay quiet (D5 sanity).

### Phase 4 — scan-program assembly + integration
- `scan_program.py`: serialise the §5 schema (+ `meta`: fixture pose path, config SHA, RNG seed,
  timestamp, `q_current`).
- `run_viewpoint_planner.py`: CLI — `--arm {hold,move}`, `--nominal-pose`, `--intrinsics-yaml`,
  `--extrinsics-yaml`, `--out scan_program.json`; reads `/joint_states` for `q_current`. Runs in
  `fabrica-kuka-pdz8`.
- Repoint `tools/plan_and_display.py` to load + animate `scan_program.json` (drop the inline
  `half_circle_waypoints` / `plan_to_flange_pose` path).
- Repoint `scan_fixture.py` (container) to load `scan_program.json` and execute+capture.
- **Test — end-to-end in mock:** `run_viewpoint_planner.py` → `scan_program.json` →
  `plan_and_display.py` animates it in RViz; then dry-run `scan_fixture.py` against mock control.

### Phase 5 — hardware bring-up (mirrors `live_fixture_relocation_test_protocol.md` Phase 4)
- Re-apply the gripper-finger ACM exemption after any `move_group` restart (handoff §5).
- Park the non-scanning arm at `first_joint_waypoint(motion_pkl, idle_role)` (via `park_other_arm`,
  as the current scan already does).
- `run_viewpoint_planner.py --arm hold` → stage `scan_program.json` into the container →
  `scan_fixture.py --arm hold` (person on the e-stop).
- Repeat `--arm move` (its own full-fixture scan). Average both independent estimates →
  `fixture_pose_correction.json`; review `dx_m/dy_m/dyaw_rad`.

---

## 7. Decisions — all resolved 2026-09-06

| Item | Resolution |
|---|---|
| `W` weighting (D5) | `JOINT_MOBILITY = [10,5,1,1,1,3,5]` (A1..A7), `W_COST = 1/JOINT_MOBILITY = [0.10,0.20,1,1,1,0.33,0.20]`. |
| CHOMP now vs later | **Now.** `chomp` pipeline added + one `move_group` relaunch, Phase 3. |
| Asymmetric far-side coverage | **Live with it** for now. Take whatever feasible viewpoints the arm's own side yields; the other arm's independent scan covers the opposite side. Revisit only if averaging quality is poor. |
| Camera intrinsics | **Committed:** `~/fixture-relocation-scan/config/camera_intrinsics_realsense.yaml` (`realsense_1` real; `realsense_2` placeholder pending its own `camera_info`). Rectified stream, `d = 0`. |
| N-seed IK | **5 concurrent `/compute_ik`** (reentrant group + `MultiThreadedExecutor`). Sequential fallback ~1–2 s if the server serialises. `trac_ik` only if diversity is inadequate (out of scope). |
| `q_current` freshness | Park the idle arm, then generate the program, then run — do not move the scanning arm between generate and run (the program is planned against the joint state at generation time). |

---

## 8. Residual uncertainty (resolve during Phase 1 unless noted)

| # | Unknown | Impact if wrong | How it gets nailed |
|---|---|---|---|
| U1 | **`realsense_2` intrinsics** are a placeholder copy of `realsense_1`. | ~1–2 px error in the visibility gate for the `move`-arm scan; sub-mm on marker-size scoring. Harmless for geometry bring-up. | Capture `/realsense_2/.../color/camera_info` once, replace the block. Before Phase 5 `--arm move`. |
| U2 | **Extrinsic frame convention** — CONFIRMED 2026-09-06: `T_flange_cam` maps to the RealSense **colour / left-imager optical frame** (`camera_color_optical_frame`) — origin at the lens, two axes in the image plane, `+Z` out along the optical axis (`+X` right, `+Y` down, per REP-103 / the intrinsics `cx,cy` convention). Not a design risk any more. | — | Residual is only the code direction (`T_flange_cam` vs its inverse); caught by the routine Phase 1 FK-projection sanity check (FK a known config, compose `T_base_flange · T_flange_cam`, overlay the predicted marker projection on a live rectified frame — the check `plan_and_display` already leans on). |
| U3 | **Tool-length ambiguity** — `_T_EE_TCP` uses URDF 0.1355 m; `look_at_pose.FLANGE_TO_FINGERTIP_M = 0.1505`. | Only the `min_tcp_z` floor + collision clearance shift ~15 mm; camera placement unaffected (constrained in cam frame). | Adopt `_T_EE_TCP` (0.1355) as the single source in `robot_defs.py`; keep the 0.19 m floor which already budgets the extra 15 mm. Note-only; not blocking. |
| U4 | **Parked-arm config** — RESOLVED 2026-09-06: park the idle arm at **`motion.pkl`'s first waypoint for that role** — `first_joint_waypoint(motion_pkl, idle_role)`, exactly what `plan_and_display.py` / `scan_fixture.park_other_arm` already use. No new SRDF state. | — | Phase 2: pin that config in the collision world and visually confirm in RViz that it clears the scanning arm's now-larger single-arm sweep over the full viewpoint set. |
| U5 | **Real KDL 5-seed diversity** on the iiwa7 — may collapse to 1–2 distinct branches. | Weaker anti-branch-hop guarantee; ordering still helps. | Measure in Phase 2 (log distinct-solution count per candidate). If routinely <2, escalate to `trac_ik` (needs a relaunch; out of current scope). |
| U6 | **`/compute_ik` server-side concurrency** — `move_group` may serialise the service. | Concurrent calls give no speedup (still ~1–2 s total). | Measure in Phase 2; accept sequential timing if so. Not a correctness risk. |
| U7 | **CHOMP convergence** on `arm_one`/`arm_two` with the pdz gripper + parked arm as a distance field. | Tier-2 fails more than expected → more tier-3 reselects, possibly program-fail. | Phase 3 tuning of `chomp_planning.yaml` (iterations, learning rate, collision clearance). Fallback: straight-line-only + reselect still solves the original problems. |
| U8 | **Board rotation in base frame** — `nominal_world_pose.json` gives `Rz(+90°)` for all markers; assumed exact and shared. | Marker-corner placement off by the board's true yaw → visibility gate mispredicts edge cases. | Trust the file (it is the same source the frame-chain sanity in handoff §3 validated to 0.6°); re-derive from the measured lock-on pose in the perception-in-the-loop future work. |

None of U1–U8 blocks starting Phase 0. With U2 and U4 now resolved, the only items that touch
*design correctness* (vs. tuning) are the routine Phase 1 FK-projection sanity check and the
Phase 2 parked-arm clearance check — both quick, both things `plan_and_display` already exercises.

---

## 9. Implementation status (2026-09-06)

Package built at `~/fixture-relocation-scan/fixture_scan/` (all §5 modules), plus tests in
`~/fixture-relocation-scan/tests/`. Phases 0–4 are **coded**; a first mock-`move_group` run
was done and drove several fixes. **Full details + the command pipeline to inspect the
motion:** [`fixture_scanning_viewpoint_planner_session_2026-09-06_handoff.md`](fixture_scanning_viewpoint_planner_session_2026-09-06_handoff.md).

> **Follow-up (2026-09-06, same day) — see handoff §7.** The table/`mock_box` collision
> objects are now published into the namespaced planning scene (`move_group_ns.launch.py`,
> `mode:=mock`) and the estimated fixture as a run-time box (`scene_publisher.py`); the
> `+0.09 m` floor bump is **reverted** (`MIN_TCP_Z_M = 0.19`, `_INTERIOR_M = 0.175`) — the
> Phase-1 gate already converts camera→TCP so the inflation double-counted. All planner
> geometry ported to `base_link` (`robot_defs.PLANNING_FRAME`). Live camera intrinsics via
> `--intrinsics-source auto` (each camera's `camera_info`). `run_viewpoint_planner
> --execute` plays the trajectory through `/lbr_dual_arm/execute_trajectory`. Offline
> funnel after the revert: hold **60** / move **58** survivors. Hardware protocol:
> [`fixture_scanning_viewpoint_planner_test_protocol.md`](fixture_scanning_viewpoint_planner_test_protocol.md).
> **Point-cloud capture is NOT implemented** (tracker has no depth sub). The rows below
> keep their original 2026-09-06 wording where it predates this follow-up.

| Phase | Modules | State |
|---|---|---|
| 0 | `config.py`, `robot_defs.py` (arm_planner re-imports `_ARM`/`_T_EE_TCP` from here, literal fallback kept), `geometry.py`, `move_group_client.py` | code done; pure modules smoke-tested. **CHOMP is already loaded by default** on this stack — `MoveItConfigsBuilder.planning_pipelines()` auto-discovers `moveit_configs_utils/default_configs/chomp_planning.yaml` and the `libmoveit_chomp_planner_plugin.so` is installed, so no `move_group` code change was needed. A tunable local `config/chomp_planning.yaml` was added to `lbr_dual_arm_moveit_config` (src + symlinked into `install/share`); picks up on the next `move_group` relaunch. D4's "relaunch once" is therefore only needed if you edit that yaml. |
| 1 | `sampling.py`, `marker_visibility.py`, `orientation.py`, `tcp_conversion.py`, `workspace_filter.py`, `viewpoint_scoring.py`, `inputs.py`, `candidate.py`, `pipeline.run_geometry_frontend` | **done + tested** (`tests/test_fixture_scan_geometry.py`, 6 checks). The mock run showed the sampler places **camera** positions and the spec's radius `[0.10, 0.40]` m is a camera radius — the camera is ~0.09 m ahead of the pdz TCP along the tool axis, so a close camera drives the TCP/fingertip through the table (measured median TCP z ≈ 0.05 m). **Retuned** (handoff §3b): radius `[0.30, 0.65]` m, elevation `[35°, 82°]`, marker px thresholds lowered; **new Phase-1 TCP-z gate** `workspace_filter.tcp_above_floor` (reject stage `tcp_floor`) — the guard `arm_planner` always had, previously missing. **Sampling centre is the fixture** (mean of marker centres in the arm base frame), confirmed — the fixture is 0.69 m from the base so the 0.75 m filter removes most of the far hemisphere. Funnel now (hold/move): 200 → **28 / 27 scored survivors**. |
| 2 | `ik_filter.py`, `viewpoint_selection.py`, `viewpoint_ordering.py` | selection + ordering **done + tested** (4 checks). `ik_filter` **exercised on mock `move_group`**: 79/92 feasible, mean 3.22 distinct branches → U5 not a concern. **Joint weighting reverted to UNIFORM** (`JOINT_MOBILITY = ones`): D5's A1 cost 0.10 let the base joint swing ~360° between viewpoints; D5 vector kept commented for re-enable (handoff §3c). Deviation: S used un-stretched in `select_diverse` (min-max stretch collapses the greedy pick onto the top-scoring region). |
| 3 | `trajectory_planning.py` (`plan_segments`, tiers straight_line → CHOMP → bounded reselect, per-waypoint TCP-z floor via FK) | coded; **partially exercised on mock `move_group`** — trajectory generation exhausted its reselects because every viewpoint endpoint was secretly below the floor (fixed by the Phase-1 gate + retune above). **Split floor RAISED +0.09 m** for the camera↔TCP offset: endpoints `MIN_TCP_Z_M = 0.28`, interior `MIN_TCP_Z_INTERIOR_M = 0.265`. Lead-in start (measured `q_current`) warn-not-fail. `plan_segments` now logs the FK link + a planned-vs-FK TCP-z sanity line for viewpoint 0. **Deeper cause still open:** no table collision object in the planning scene, so CHOMP has no floor awareness — the raised floor + wider radius is a stopgop; see handoff §5 item 2. CHOMP goal tol 0.01 rad, attempts 6. Deviation: tier-3 = "drop the offending viewpoint and re-order the remainder", bounded by `MAX_RESELECT`. Needs a clean full mock run. |
| 4 | `scan_program.py` (build/load, §5 schema), `run_viewpoint_planner.py` (CLI), `visualization.py` (§13 MarkerArray + DisplayTrajectory) | `scan_program` round-trip **tested** (`tests/test_fixture_scan_scan_program.py`). CLI `--geometry-only` path **run-verified**; full path needs `move_group`. Integration is **additive**: `tools/plan_and_display.py --scan-program …` animates a program (no `move_group`), `scan_fixture.py --scan-program …` executes its trajectories instead of the half-circle orbit — the old paths are untouched when the flag is absent. |
| 5 | hardware bring-up | not started (needs the rig). |

**To finish verification / inspect the motion:** the four-terminal command pipeline is in
[`fixture_scanning_viewpoint_planner_session_2026-09-06_handoff.md`](fixture_scanning_viewpoint_planner_session_2026-09-06_handoff.md) §4.
Next-step checklist is handoff §5 — with the collision scene done (follow-up above), the
priority is a **clean full mock run** (item 1), then the data-driven radius/elevation/px
re-tune (item 3).

Open items carried forward: U1 (`realsense_2` intrinsics — **resolved**, live `camera_info`,
handoff §7e), U5 (real KDL 5-seed diversity — mock run gave mean 3.22, not a concern), U6
(`/compute_ik` server concurrency — `compute_ik_batch` fires concurrently, falls back to
~5·N serial), U7 (CHOMP convergence — table box now in the scene; tune
`config/chomp_planning.yaml` if it still struggles).
