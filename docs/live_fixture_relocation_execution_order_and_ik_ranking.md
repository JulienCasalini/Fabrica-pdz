# Live Fixture Relocation: Execution Order, IK Ranking, and Path Planning

This document reconstructs the implementation invoked by:

```bash
# Terminal A
cd ~/Masterthesis-vision
scripts/launch_host_realsense.sh

# Terminal B
ros2 launch lbr_dual_arm_bringup hardware.launch.py

# Terminal C
ros2 launch lbr_dual_arm_pdz_bringup move_group_ns.launch.py \
  mode:=hardware use_cartesian_impedance:=true

# Fixture localization
cd ~/Fabrica-pdz
scripts/live_fixture_relocation/01_left_hold_lockon.sh --plan plumbers_block_new_3
scripts/live_fixture_relocation/02_right_move_lockon.sh --plan plumbers_block_new_3

# Terminal D, for real grasp execution
source ~/gripper/ros2/servo_gripper/setup_gripper_env.sh
ros2 launch servo_gripper dual_grippers.launch.py

# Correct, validate, and execute the plan
scripts/live_fixture_relocation/03_corrected_plan.sh \
  --plan plumbers_block_new_3 --gripper --yield
```

> ## ⚠ Partially superseded — scan-viewpoint planner retune, 2026-09-10
>
> This document reconstructs the planner as it stood **before** the 2026-09-10 retune.
> The corrected-pickup IK half (§14 onward) is unchanged. The scan-viewpoint half has
> these behavioural changes — treat the affected sections below as historical:
>
> | # | Was (this doc) | Now | Sections now stale |
> |---|---|---|---|
> | 4.2 | radius band [0.30, 0.65] m | **[0.20, 0.50] m** | §4.2 |
> | — | N = 200 samples | **N = 500** | §4, §12 |
> | 5.1 | optical axis forced onto the marker ray, roll-only search | **closed-form geodesic tilt of a reference orientation `R_ref`; objective `centered`/`min_rotation`/`balanced` (default `balanced`)**; `R_ref` from FK at `q_current` (or a home pose) | §5.1, §24, §25.2 |
> | 6 | reject z_TCP < 0.19 m, ‖p_TCP−p_base‖ > 0.75 m | **z < 0.15 m, radius > 0.65 m** | §6 |
> | 7 | S = 0.25 D + 0.35 M + 0.20 A + 0.20 R | **0.50 D + 0.35 M + 0.20 A + 0.40 R** | §7 |
> | 8.2 | 5 concurrent `/compute_ik` seeds | **10** | §8.2 |
> | — | branch pick = argmin‖q−q_seed‖, no post-IK check | **+ FK marker-visibility re-check on each collision-free branch, nearest-branch-first** | §8.4, §8.5 |
> | 11 | interior TCP-z floor 0.175 m | **0.15 m (equal to the endpoint floor)** | §11.1 |
> | 11.2 | tier 1 straight-line accept, tier 2 CHOMP 5.0 s × 6 | **CHOMP always, 1.0 s × 3, `===== CHOMP ACTIVE =====` banner** | §11.1, §11.2 |
> | 11.3 | failed segment → drop viewpoint, shrink toward MIN | **drop + pull a replacement from the IK-feasible reserve**; `MAX_RESELECT` 3 → 12 + a 120 s wall-clock budget | §11.3, §28 |
> | 12 | vp0 = 2-opt tour start (may drift off the nearest) | **vp0 pinned to the viewpoint nearest `q_current`, fixed through 2-opt**, per arm | §10, §12 |
>
> All of the above are now runtime-tunable from
> `~/fixture-relocation-scan/config/viewpoint_planner.yaml` (loaded at import, folded into
> `scan_program.json:meta.config_sha`). Offline check: `tools/funnel_smoke.py`.

> ## ⚠ Partially superseded — corrected-pickup review auto-accept + candidate reuse, 2026-09-14
>
> §§16, 17, 19, 19.1, 20, 21, and finding 1 of §23 describe the corrected-pickup review and
> the final executed patch **as they stood before this change**. As of 2026-09-14:
>
> | # | Was (this doc) | Now |
> |---|---|---|
> | §16 | Operator must type y/n per candidate | **Default: auto-accept** the top-ranked candidate per pickup, no prompt. `--interactive` (reviewer) / `INTERACTIVE_MOVEIT=1` (`03_corrected_plan.sh`) restores the y/n prompt. |
> | §17 step 2 | "Regenerates the current FK-valid candidate set" (full ~80-seed x2-regularization search) just to relocate the approved config in it | **Single FK/bounds check** of the approved config against the same tolerances — no candidate regeneration. |
> | §19 / §19.1 | The final ROS wrapper repatches **without** the approved-candidate file — reviewed and executed plans could differ | **Fixed.** `03_corrected_plan.sh` now passes the review's approved-candidate file through to the ROS wrapper as `APPROVED_CANDIDATES`, and `run_corrected_plan.sh` forwards it to its own patch invocation as `--approved-candidates`. The executed plan is now provably the one reviewed in RViz — §19.1's 16-local-seed selection is now only a fallback for a pickup that has no approved candidate (e.g. `--no-preview-moveit`, or a diagnostic `--pickup` review that only covered some pickups). |
> | §20 steps 14-15 | "Re-run the patcher... without the approval JSON" | Re-runs the patcher **with** the approval JSON (when the review produced one). |
> | §21 table, "Human selection" row, execution column | "No; wrapper currently omits approved selection" | **Yes**, via `APPROVED_CANDIDATES`. |
> | §23 finding 1 | Listed as an open discrepancy | **Resolved** — see
>   [`../handoff_docs/live_fixture_relocation_moveit_autoaccept_and_candidate_reuse_handoff_2026-09-14.md`](../handoff_docs/live_fixture_relocation_moveit_autoaccept_and_candidate_reuse_handoff_2026-09-14.md). |
>
> Also new: the 80-seed (and 16-seed fallback) IK candidate searches print progress every 20
> seeds (seed count, FK-valid count, elapsed time, ETA) instead of going silent, and every
> `frlr_say "[i/N] ..."` step announcement in the shell scripts now renders a text progress
> bar. §§14.3, 15, and the `[patch]`/`[review]` log excerpts elsewhere in this doc are
> otherwise unaffected — the search algorithm, seeds, scores, and tolerances are unchanged.

The reconstruction is based on the implementation as it exists in the local repositories. It distinguishes two separate IK-ranking systems:

1. **Scan-viewpoint IK:** used while choosing wrist-camera lock-on viewpoints.
2. **Corrected-pickup IK:** used after fixture localization while correcting grasp targets.

These systems use different seeds, filters, scores, and path-planning procedures.

## 1. Arm and camera mapping

| Script | Logical role | Robot | Physical side | Camera | Other/idle arm |
|---|---|---|---|---|---|
| `01_left_hold_lockon.sh` | `hold` | `lbr_one` | left | `realsense_1` | `move` / `lbr_two` |
| `02_right_move_lockon.sh` | `move` | `lbr_two` | right | `realsense_2` | `hold` / `lbr_one` |

The scripts run sequentially. Consequently, the right-arm run starts from the physical robot state left behind by the left-arm run.

The scan planner works in the common MoveIt planning frame `base_link`. The fixed arm-base origins in that frame are:

$$
{}^{\mathrm{base}}p_{\mathrm{lbr\_one\_link\_0}}
=
\begin{bmatrix}0 & -0.42 & 0\end{bmatrix}^{\mathsf T}\ \mathrm{m},
$$

$$
{}^{\mathrm{base}}p_{\mathrm{lbr\_two\_link\_0}}
=
\begin{bmatrix}0 & +0.42 & 0\end{bmatrix}^{\mathsf T}\ \mathrm{m}.
$$

There is no rotation between these arm-base frames and `base_link` in this model.

## 2. Important correction to the intuitive order

The implemented lock-on order is **not**:

```text
live fixture estimate -> spherical sampling -> IK ranking -> path planning
```

Instead, the live fixture estimate is obtained only after the robot has planned and moved to a camera viewpoint:

```text
offline nominal fixture pose
        |
        v
live scanning-arm joints + expected idle-arm parked joints
        |
        v
spherical camera-position sampling
        |
        v
orientation and visibility filtering
        |
        v
camera-to-TCP conversion and workspace filtering
        |
        v
viewpoint quality ranking
        |
        v
IK generation, filtering, and branch selection
        |
        v
diverse viewpoint selection
        |
        v
joint-travel ordering
        |
        v
collision-checked trajectory planning
        |
        v
truncate the program to its first viewpoint
        |
        v
physically park the idle arm and move the scanning arm
        |
        v
ArUco detection and pose averaging
        |
        v
live hold_board_pose.json or move_board_pose.json
```

Thus, the phrase **initial estimate** refers to the offline nominal board pose used to aim the camera, not a new live estimate from the current session.

## 3. Inputs acquired before scan-viewpoint sampling

For either arm, the viewpoint planner first acquires the following inputs.

### 3.1 Nominal fixture pose

The planner reads:

```text
logs/kuka_pdz8_cm_aruco/<plan>/fixture/nominal_world_pose.json
```

If this file is absent, `frlr_export_nominal_if_missing` generates it from `fixture/markers.json`. It contains the nominal board origin in:

- `world`,
- `lbr_one_link_0`, and
- `lbr_two_link_0`.

It also contains the exact OpenCV ArUco board IDs and marker-corner geometry.

This is offline, as-planned geometry. It is not a live camera measurement.

### 3.2 Live scanning-arm state

The active arm's seven joints are read from:

```text
/lbr_dual_arm/joint_states
```

Let this state be:

$$
q_{\mathrm{current}} \in \mathbb{R}^7.
$$

It is used as:

- the start of the first scan trajectory,
- the first scan-viewpoint IK seed,
- the reference for current camera orientation, and
- the fixed start node during execution-order optimization.

### 3.3 Expected idle-arm parked state

The other arm's configuration is taken from its first joint waypoint in the original `motion.pkl`:

$$
q_{\mathrm{idle}} \in \mathbb{R}^7.
$$

This state is inserted into MoveIt's robot state during scan IK, collision validity, FK, and CHOMP calls. The intent is to treat the parked arm as a static obstacle.

At this planning point, however, the idle arm may not yet physically be at that configuration. It is moved there later, immediately before scan-viewpoint execution.

### 3.4 Camera calibration and current orientation

The planner loads:

- live color-camera intrinsics from the arm's `camera_info` topic, if available;
- otherwise, the configured intrinsics YAML;
- the flange-to-camera extrinsic $T_{\mathrm{flange,cam}}$; and
- the current flange pose from MoveIt FK.

The current camera orientation is computed as:

$$
R_{\mathrm{base,cam,current}}
=
R_{\mathrm{base,flange,current}}
R_{\mathrm{flange,cam}}.
$$

If current flange FK fails, orientation closeness cannot be computed and all surviving candidates later receive the neutral orientation score $R_i=0.5$.

## 4. Spherical camera-position sampling

The planner generates exactly:

$$
N=200
$$

camera-position candidates around the nominal marker centroid $c_F$.

Candidate $i$ is:

$$
p_i = c_F + r_i d_i,
$$

where $d_i$ is a unit direction and $r_i$ is a sampled radius.

### 4.1 Fibonacci directions

Directions use an equal-area Fibonacci lattice over an upper-hemisphere elevation band. Elevation is measured from the fixture plane:

- $0^\circ$: grazing the plane;
- $90^\circ$: directly above the fixture.

The configured interval is:

$$
e_i \in [35^\circ,82^\circ].
$$

For $i\in\{0,\ldots,N-1\}$:

$$
z_{\min}=\sin(35^\circ),
\qquad
z_{\max}=\sin(82^\circ),
$$

$$
z_i=z_{\min}+(z_{\max}-z_{\min})\frac{i+0.5}{N},
$$

$$
\rho_i=\sqrt{1-z_i^2},
$$

$$
\phi_i=i\gamma,
\qquad
\gamma=\pi(3-\sqrt{5}),
$$

$$
d_i=
\begin{bmatrix}
\rho_i\cos\phi_i\\
\rho_i\sin\phi_i\\
z_i
\end{bmatrix}.
$$

Uniform spacing in $z$ gives equal-area sampling over the elevation band and avoids latitude/longitude clustering.

### 4.2 Radius sampling

Each radius is drawn independently from:

$$
r_i\sim\mathcal{U}(0.30,0.65)\ \mathrm{m}.
$$

The NumPy random generator uses seed `42`, making the samples deterministic for a fixed configuration.

## 5. Per-position orientation optimization and marker visibility

At every sampled camera position, the planner considers every marker in the ArUco board.

### 5.1 Look-at orientation

For marker $m$, the camera optical $+Z$ axis is pointed at the marker center:

$$
v_m=
\frac{p_m-p_{\mathrm{cam}}}
{\lVert p_m-p_{\mathrm{cam}}\rVert_2}.
$$

This constructs a nominal look-at rotation. The planner then evaluates 72 equally spaced rolls about the optical axis and selects the roll with minimum SO(3) geodesic rotation from the live camera orientation.

The implementation does not optimize all three orientation degrees of freedom independently. Camera position fixes the marker ray, the optical axis is placed on that ray, and only optical-axis roll is searched.

### 5.2 Visibility hard gates

The marker's four physical corners are transformed into the camera frame and pinhole-projected. A marker is rejected if any of the following holds:

| Gate | Rejection condition |
|---|---|
| Camera plane | Any marker corner has camera-frame $z\leq10^{-4}$ m |
| Ray alignment | Optical-axis/ray angle $>30^\circ$ |
| Image containment | Minimum image-border margin $<8$ px |
| Projected size | Minimum projected marker-edge length $<8$ px |
| Incidence | Marker incidence angle $>60^\circ$ |

These are hard constraints. A high score elsewhere cannot compensate for failing one of them.

### 5.3 Marker-quality score

For survivors, projected-size credit is linearly mapped from zero at 8 px to one at 28 px:

$$
s_{\mathrm{size}}
=
\operatorname{clip}_{[0,1]}
\left(
\frac{\mathrm{pxSize}-8}{28-8}
\right).
$$

Incidence credit is one at or below $12^\circ$ and zero at $60^\circ$:

$$
s_{\mathrm{inc}}
=
\operatorname{clip}_{[0,1]}
\left(
\frac{\theta_{\mathrm{inc}}-60}{12-60}
\right).
$$

The distance term is one inside the preferred interval $[0.12,0.35]$ m and decays linearly outside it toward the configured sampling-radius boundaries.

The combined marker-quality score is:

$$
M_i=
\operatorname{clip}_{[0,1]}
\left[
\left(0.6s_{\mathrm{size}}+0.4s_{\mathrm{inc}}\right)
\left(0.5+0.5s_{\mathrm{markerDistance}}\right)
\right].
$$

The image-margin score is:

$$
A_i=
\operatorname{clip}_{[0,1]}
\left(
\frac{\mathrm{marginPx}-8}{45-8}
\right).
$$

At a sampled position, the selected marker is the accepted marker with maximum $M_i$. A tie is broken in favor of the orientation requiring less rotation from the live camera orientation.

## 6. Camera-to-TCP conversion and workspace gates

Each surviving camera pose is converted first to a flange pose and then to a PDZ gripper TCP pose:

$$
T_{\mathrm{base,flange}}
=
T_{\mathrm{base,cam}}
T_{\mathrm{flange,cam}}^{-1},
$$

$$
T_{\mathrm{base,TCP}}
=
T_{\mathrm{base,flange}}
T_{\mathrm{EE,TCP}}.
$$

The fixed end-effector-to-TCP transform is:

$$
T_{\mathrm{EE,TCP}}=
\begin{bmatrix}
0&1&0&0\\
-1&0&0&0\\
0&0&1&0.1355\\
0&0&0&1
\end{bmatrix}.
$$

This corresponds to a $-90^\circ$ rotation about flange Z and a $0.1355$ m translation along flange Z.

The candidate is hard-rejected if:

$$
\left\lVert
p_{\mathrm{TCP}}-p_{\mathrm{armBase}}
\right\rVert_2>0.75\ \mathrm{m},
$$

or:

$$
z_{\mathrm{TCP}}<0.19\ \mathrm{m}.
$$

All subsequent IK and trajectory constraints target `lbr_one_pdz_gripper_tcp` or `lbr_two_pdz_gripper_tcp`, not the camera or flange.

## 7. Viewpoint quality ranking before IK

Workspace survivors are scored before IK using:

$$
S_i=0.25D_i+0.35M_i+0.20A_i+0.20R_i.
$$

Here:

- $D_i$ is inverse min-max normalized radius, so a closer sampled camera position scores higher.
- $M_i$ is marker quality.
- $A_i$ is image-border margin quality.
- $R_i$ is inverse min-max normalized rotation from the live camera orientation.

For a value $x_i$, ordinary min-max normalization is:

$$
\operatorname{norm}(x_i)
=
\frac{x_i-x_{\min}}{x_{\max}-x_{\min}}.
$$

The inverse version is:

$$
\operatorname{invNorm}(x_i)
=
1-\operatorname{norm}(x_i).
$$

Therefore:

$$
D_i=\operatorname{invNorm}(r_i),
\qquad
R_i=\operatorname{invNorm}(\theta_{\mathrm{current},i}).
$$

Normalization is over the current surviving set. If the range is numerically zero, the implementation returns 0.5 for that term.

Candidates are sorted in descending $S_i$ order before any IK calls occur.

## 8. Scan-viewpoint IK generation and ranking

This section answers which metrics rank scan-viewpoint IK candidates.

### 8.1 Candidate processing order

Viewpoint candidates are visited in descending viewpoint-quality score $S_i$.

This is a ranking of Cartesian viewpoints. It is separate from the ranking of multiple joint-space IK branches for a single viewpoint.

### 8.2 IK seeds

For each Cartesian TCP target, five `/compute_ik` calls are sent concurrently.

The seeds are:

1. the current chained seed $q_{\mathrm{seed}}$;
2. four independent configurations sampled uniformly across the explicit joint limits.

For the first candidate:

$$
q_{\mathrm{seed}}=q_{\mathrm{current}}.
$$

After a candidate gets a selected solution:

$$
q_{\mathrm{seed}}\leftarrow q_i^*.
$$

Therefore, IK branch choice is sequential and depends on previously processed, higher-$S$ candidates.

The random generator for additional IK seeds uses seed `43`, namely `RNG_SEED + 1`.

### 8.3 MoveIt IK request

Each request uses:

- group `arm_one` or `arm_two`;
- the corresponding PDZ gripper TCP as `ik_link_name`;
- planning frame `base_link`;
- `avoid_collisions = true`;
- nominal per-call timeout `0.05 s`;
- the idle arm inserted at $q_{\mathrm{idle}}$ in the robot state.

The client allows an 8-second wall-clock gather budget for each future in the seed batch.

### 8.4 Hard filtering

Returned solutions are filtered in this order:

1. Remove solutions outside the explicit iiwa joint limits.
2. Deduplicate branches.
3. Call `/check_state_validity` for each distinct branch.
4. Remove every branch reported in collision or otherwise invalid.

Two solutions $q_a$ and $q_b$ are treated as duplicates unless:

$$
\max_j |q_{a,j}-q_{b,j}|>3^\circ.
$$

### 8.5 Actual branch-ranking metric

Among collision-free branches, the winner is:

$$
q_i^*
=
\underset{q\in\mathcal{Q}_{i,\mathrm{valid}}}{\arg\min}
\lVert q-q_{\mathrm{seed}}\rVert_W,
$$

where:

$$
\lVert\Delta q\rVert_W
=
\sqrt{
\sum_{j=1}^{7}W_j(\Delta q_j)^2
}.
$$

The current configuration is:

$$
W=
\begin{bmatrix}
1&1&1&1&1&1&1
\end{bmatrix}.
$$

Consequently, the implemented metric is ordinary Euclidean joint distance in radians:

$$
\lVert q-q_{\mathrm{seed}}\rVert_2.
$$

Scan-viewpoint IK branch ranking does **not** use:

- manipulability or Jacobian conditioning;
- Yoshikawa manipulability;
- singularity margin;
- joint-limit margin, beyond the hard limit check;
- Cartesian error as a soft score;
- path length; or
- viewpoint score $S_i$ inside the within-pose branch comparison.

The viewpoint score controls the order in which Cartesian targets are processed. Within one target, joint distance from the chained seed is the only branch-ranking score.

## 9. Diverse viewpoint selection

IK-feasible candidates are not simply truncated to the top eight by $S_i$.

The target is normally eight viewpoints, constrained to the configured range of five through ten. If five or fewer candidates are feasible, all are returned, with a warning when fewer than five survive.

The first selected viewpoint is:

$$
i_1=\underset{i}{\arg\max}\ S_i.
$$

For every later choice, define angular distance:

$$
\theta_{ij}
=
\arccos
\left(
\operatorname{clip}
\left(d_i^{\mathsf T}d_j,-1,1\right)
\right),
$$

and radial distance:

$$
\delta^r_{ij}
=
\frac{|r_i-r_j|}{0.65-0.30}.
$$

The pairwise diversity measure is:

$$
\delta_{ij}
=
0.8\frac{\theta_{ij}}{\pi}
+
0.2\delta^r_{ij}.
$$

For each unselected candidate, its diversity from the selected set $\mathcal{S}$ is its distance from the nearest already-selected viewpoint:

$$
\Delta_i=\min_{j\in\mathcal{S}}\delta_{ij}.
$$

The next viewpoint maximizes:

$$
J_i=0.5S_i+0.5\Delta_i.
$$

This is greedy farthest-point selection. Angular coverage has four times the internal weight of radial diversity.

## 10. Viewpoint execution ordering

The selected viewpoints are reordered to reduce joint travel. For selected joint configurations $q_i$ and $q_j$:

$$
C(i,j)=\lVert q_i-q_j\rVert_W.
$$

Because $W$ is uniform, this is Euclidean joint distance.

The algorithm is:

1. Start at the selected viewpoint closest to $q_{\mathrm{current}}$.
2. Build an open path with greedy nearest-neighbor selection.
3. Apply open-path 2-opt local improvement for at most 20 passes.
4. Keep $q_{\mathrm{current}}$ as a fixed start rather than a visited viewpoint.

The cost of an order $o=(o_1,\ldots,o_n)$ is:

$$
L(o)
=
\lVert q_{o_1}-q_{\mathrm{current}}\rVert_W
+
\sum_{k=1}^{n-1}
\lVert q_{o_{k+1}}-q_{o_k}\rVert_W.
$$

## 11. Scan trajectory planning

The trajectory planner processes:

1. the lead-in $q_{\mathrm{current}}\rightarrow q_{o_1}$; then
2. every consecutive pair $q_{o_k}\rightarrow q_{o_{k+1}}$.

It uses three tiers.

### 11.1 Tier 1: direct joint interpolation

For endpoints $q_a$ and $q_b$:

$$
q(t)=(1-t)q_a+tq_b,
\qquad t\in[0,1].
$$

The coarse trajectory is sampled so that the maximum change of any joint between consecutive waypoints is at most $2^\circ$.

It is then densified to a maximum step of $1^\circ$ and every dense waypoint is sent through `/check_state_validity`.

The idle arm remains pinned at $q_{\mathrm{idle}}$.

An independent TCP-height check uses FK:

$$
z_{\mathrm{TCP}}\geq0.19\ \mathrm{m}
\quad\text{at segment endpoints},
$$

$$
z_{\mathrm{TCP}}\geq0.175\ \mathrm{m}
\quad\text{at interior waypoints}.
$$

The measured first waypoint of the lead-in is special: if its TCP is below the endpoint floor, the planner warns but does not reject it because that waypoint is the robot's already-existing physical state.

If collision and height checks pass, the segment is accepted as `straight_line`.

### 11.2 Tier 2: CHOMP

If the straight joint interpolation fails, the planner explicitly requests MoveIt's `chomp` pipeline with:

| Parameter | Value |
|---|---:|
| Planning attempts | 6 |
| Allowed planning time | 5.0 s |
| Joint-goal tolerance | 0.01 rad |
| Velocity scaling | 0.1 |
| Acceleration scaling | 0.1 |
| Workspace | $[-2,2]^3$ m |

The request contains the active-arm start configuration and the pinned idle-arm configuration. MoveIt/CHOMP internally uses the start-to-goal interpolation as its initial trajectory.

The returned CHOMP path is not accepted blindly. It is densified to the same $1^\circ$ maximum joint step, checked again with `/check_state_validity`, and checked against the TCP-height floors.

### 11.3 Tier 3: drop and reorder

If CHOMP also fails, the implementation removes one viewpoint and reruns joint-travel ordering. It allows at most three successful reselection cycles and refuses to reduce the program below five viewpoints.

There is an implementation discrepancy in the current code:

- The comment says the failed segment's destination viewpoint should be dropped.
- For an inter-viewpoint failure, the current index calculation drops the preceding/source viewpoint.
- For a failed live-state lead-in, it correctly drops viewpoint 0.

This discrepancy should be considered when interpreting trajectory-reselection logs.

## 12. What the lock-on scripts actually execute

The full planner normally selects and plans multiple viewpoints. Immediately afterward, the shell flow truncates the serialized scan program:

```python
p["viewpoints"] = [p["viewpoints"][0]]
p["meta"]["n_viewpoints"] = 1
p["meta"]["segment_tiers"] = p["meta"].get("segment_tiers", [])[:1]
```

Therefore:

- spherical sampling evaluates 200 positions;
- IK can be attempted for many scored survivors;
- diverse selection normally chooses eight viewpoints;
- trajectory planning can plan the whole eight-viewpoint route;
- but only ordered viewpoint 0 and its lead-in trajectory are retained and executed.

The live execution order after truncation is:

1. Compare the saved lead-in's first joint state with the live scanning-arm state.
2. Warn or gate if their maximum per-joint difference exceeds `SEAM_TOL_DEG`, default $1^\circ$.
3. Cycle the combined joint-trajectory controller inactive and active.
4. Plan the idle arm from its monitored live state to its first `motion.pkl` waypoint.
5. Execute that idle-arm parking trajectory.
6. Execute the scanning arm's saved lead-in to viewpoint 0.
7. Wait for an ArUco lock-on.
8. Average the live board pose.
9. Write the arm-specific board-pose JSON.

### 12.1 Idle-arm park planner

The idle-arm park uses a separate MoveIt joint-goal request with:

- 20 planning attempts;
- 8 seconds allowed planning time;
- velocity scaling 0.1;
- acceleration scaling 0.1;
- joint-goal tolerance $10^{-3}$ rad.

The request does not explicitly set `pipeline_id` or `planner_id`. Therefore, the actual planning algorithm is MoveIt's configured default. Source comments call this an RRTConnect path, but that planner is not explicitly selected in the request itself.

### 12.2 Live board-pose estimate

The tracker subscribes to:

- rectified RGB image;
- color `CameraInfo`; and
- the arm's flange pose topic.

OpenCV estimates $T_{\mathrm{cam,board}}$. The tracker composes:

$$
T_{\mathrm{armBase,board}}
=
T_{\mathrm{armBase,flange}}
T_{\mathrm{flange,cam}}
T_{\mathrm{cam,board}}.
$$

The first detection is used only to establish lock-on and retain its reprojection error. Then up to ten samples, approximately 0.1 seconds apart, are collected.

Translations are averaged arithmetically:

$$
\bar p=\frac{1}{K}\sum_{k=1}^{K}p_k.
$$

Rotations are averaged with SciPy's rotation mean. The resulting transform is written to:

```text
fixture/hold_board_pose.json
```

or:

```text
fixture/move_board_pose.json
```

## 13. Combining the two fixture measurements

`03_corrected_plan.sh` converts each arm-relative estimate into the world frame using the nominal fixed arm-base translation.

For arm $a$:

$$
p^{a}_{\mathrm{world,measured}}
=
p^{a}_{\mathrm{armBase,measured}}
+
\left(
p_{\mathrm{world,nominal}}
-p^{a}_{\mathrm{armBase,nominal}}
\right).
$$

The planar translation estimate is:

$$
\Delta p^a_{xy}
=
p^{a}_{\mathrm{world,measured},xy}
-p_{\mathrm{world,nominal},xy}.
$$

The final translation correction is the arithmetic mean of the two arm estimates:

$$
\begin{bmatrix}
\Delta x\\
\Delta y
\end{bmatrix}
=
\frac{1}{2}
\left(
\Delta p^{\mathrm{hold}}_{xy}
+
\Delta p^{\mathrm{move}}_{xy}
\right).
$$

Yaw is similarly averaged:

$$
\Delta\psi
=
\frac{1}{2}
\left[
(\psi_{\mathrm{hold}}-\psi_{\mathrm{nominal}})
+
(\psi_{\mathrm{move}}-\psi_{\mathrm{nominal}})
\right].
$$

No reprojection-error weighting is applied. The two arm estimates have equal weight.

The patcher refuses corrections with:

$$
\sqrt{\Delta x^2+\Delta y^2}>0.15\ \mathrm{m}
$$

or:

$$
|\Delta\psi|>30^\circ.
$$

When `ZERO_YAW=1`, the computed yaw is preserved as a diagnostic field, but the applied yaw is set to zero.

## 14. Corrected-pickup IK: a separate ranking system

After fixture localization, the default `03_corrected_plan.sh` starts a plan-only MoveIt/RViz review. For `plumbers_block_new_3`, the script later requires five validated pickups:

- one hold-arm pickup; and
- the move-arm pickup associated with every assembly step.

This corrected-pickup IK generation and ranking is independent of the scan-viewpoint IK described earlier.

### 14.1 Corrected Cartesian grasp target

The fixture's planar correction is applied to each nominal pickup pose. The exact existing offline grasp conversion is reused to compute the desired gripper target.

If the arm has a force/torque sensor, the target position is additionally converted to the sensor convention before IK.

### 14.2 Candidate sources

The reviewer first attempts a nominal-to-corrected continuation candidate. The Cartesian correction is divided into steps limited by:

$$
\Delta p_{\max}=1.0\ \mathrm{cm},
\qquad
\Delta\theta_{\max}=1.0^\circ.
$$

Each continuation step uses regularized least-squares IK followed by up to five finite-difference damped-least-squares projections.

The DLS update uses damping $\lambda=0.03$:

$$
\Delta q
=
-J^{\mathsf T}
\left(JJ^{\mathsf T}+\lambda^2I\right)^{-1}e.
$$

The residual combines translation in centimeters with a scaled rotation vector:

$$
e=
\begin{bmatrix}
p_{\mathrm{target}}-p_{\mathrm{FK}}\\
10\,\operatorname{rotvec}
\left(R_{\mathrm{target}}R_{\mathrm{FK}}^{\mathsf T}\right)
\end{bmatrix}.
$$

It then generates 80 bounded general starts:

- 16 local starts: nominal plus 15 uniformly perturbed configurations;
- 64 full-range Latin-hypercube starts.

For the local seeds:

$$
q_{s,j}
=
\operatorname{clip}
\left(
q_{\mathrm{nominal},j}+u_j,
q_j^{\min},q_j^{\max}
\right),
$$

where:

$$
u_j\sim\mathcal{U}(-0.15,0.15)\ \mathrm{rad}.
$$

The local seed generator uses seed `0`. The Latin-hypercube generator uses seed `20260907`.

### 14.3 IK solving and fallback

Each of the 80 starts is sent to the bounded low-level least-squares IK solver with full-orientation matching and regularization parameter 1.0.

If no candidate exists after the regularized pass, the same bounded starts are retried without regularization.

Subtle implementation consequence: a successful continuation candidate already makes the candidate list nonempty, so the unregularized retry will not occur even if all regularized general starts fail.

### 14.4 Corrected-pickup hard validity gates

A candidate is retained only if:

1. every active joint is within bounds;
2. FK position error is no greater than $10^{-3}$ cm; and
3. FK rotation error metric is no greater than $10^{-4}$.

The rotation metric is:

$$
e_R
=
1-
\frac{
\operatorname{trace}
\left(R_{\mathrm{FK}}^{\mathsf T}R_{\mathrm{target}}\right)
}{3}.
$$

Thus:

$$
\lVert p_{\mathrm{FK}}-p_{\mathrm{target}}\rVert_2
\leq10^{-3}\ \mathrm{cm},
$$

$$
e_R\leq10^{-4}.
$$

Candidates whose ordinary Euclidean joint difference is below $10^{-3}$ rad are deduplicated.

These are FK and joint-limit gates. Candidate discovery does not use collision state as part of its numerical score.

## 15. Corrected-pickup ranking metrics

Every FK-valid corrected-pickup configuration receives two normalized scores.

### 15.1 Manipulability/conditioning score

The Pinocchio end-effector Jacobian is expressed in a local-world-aligned frame. Its translational rows are divided by a characteristic length before singular-value decomposition:

$$
J_s=
\begin{bmatrix}
J_v/\ell\\
J_\omega
\end{bmatrix}.
$$

The raw inverse-condition metric is:

$$
\kappa^{-1}(q)
=
\frac{\sigma_{\min}(J_s(q))}
{\sigma_{\max}(J_s(q))}.
$$

It approaches zero near a singularity and is higher for better-conditioned configurations.

Across the current candidate set, it is normalized as:

$$
m_i=
\begin{cases}
0,
&\max_k\kappa^{-1}(q_k)\leq0,\\[4pt]
\dfrac{\kappa^{-1}(q_i)}
{\max_k\kappa^{-1}(q_k)},
&\text{otherwise}.
\end{cases}
$$

This is division by the maximum, not min-max normalization.

If the manipulability metric is unavailable, its stored value is `None`, it contributes zero, and ranking falls back toward the distance term.

### 15.2 Wrapped joint-distance score

For each joint, angular displacement from nominal is wrapped to $[-\pi,\pi]$:

$$
\delta_{i,j}
=
\operatorname{atan2}
\left(
\sin(q_{i,j}-q_{\mathrm{nominal},j}),
\cos(q_{i,j}-q_{\mathrm{nominal},j})
\right).
$$

The raw distance is an RMS displacement normalized by each joint's allowed span:

$$
d_i
=
\sqrt{
\frac{1}{n}
\sum_{j=1}^{n}
\left(
\frac{\delta_{i,j}}
{q_j^{\max}-q_j^{\min}}
\right)^2
}.
$$

It is converted to a higher-is-better score by reverse min-max normalization:

$$
r_i=
\begin{cases}
1,
&d_{\max}=d_{\min},\\[4pt]
1-
\dfrac{d_i-d_{\min}}
{d_{\max}-d_{\min}},
&\text{otherwise}.
\end{cases}
$$

### 15.3 Combined review score

The final ranking score is:

$$
\operatorname{score}_i
=
0.5m_i+0.5r_i.
$$

Candidates are presented in descending score order.

The corrected-pickup score does not directly include:

- collision state;
- MoveIt path length;
- trajectory duration;
- clearance;
- joint-limit margin beyond the hard in-bounds gate;
- FK residual beyond the hard acceptance gates; or
- the scan-viewpoint score $S_i$.

## 16. Plan-only MoveIt review of corrected pickup candidates

For each corrected pickup, the reviewer presents candidates in descending score order. For each presented candidate it prints:

- combined score;
- inverse-condition/manipulability value;
- wrapped normalized joint distance;
- seed source and index;
- nominal joint vector; and
- candidate joint vector.

Unless `--no-moveit` is used, it then asks CHOMP to plan from the nominal pickup configuration to the candidate configuration and publishes the returned trajectory to RViz.

No execution action is sent during this stage.

The operator may:

- accept the displayed candidate; or
- reject it and view the next ranked candidate.

The accepted joint goal is written to a JSON file bound to the SHA-256 hash of the source `motion.pkl`.

## 17. First corrected-plan patch

The first patch performed directly by `03_corrected_plan.sh` receives the operator-approved candidates.

For each pickup, the patcher:

1. Regenerates the current FK-valid candidate set.
2. Verifies that the approved configuration is still present within Euclidean tolerance $10^{-4}$ rad.
3. Uses that approved configuration as the corrected grasp configuration.
4. Computes a hover pose exactly 5 cm above the corrected grasp with unchanged orientation.
5. Solves the hover pose near a nominal hover reference.
6. Retargets the existing incoming approach prefix to end at the corrected hover.
7. Solves a vertical descent from hover to grasp.
8. Reverses the descent for the vertical lift.
9. Blends the lifted path back into the nominal departure.
10. Collision-checks every newly generated waypoint with the patcher's robot/workcell collision function.

### 17.1 Incoming-prefix retargeting

For original path $q_0,\ldots,q_{N-1}$ and corrected endpoint $q_c$, define:

$$
\Delta q=q_c-q_{N-1}.
$$

The retargeted waypoint is:

$$
q_i'=q_i+\frac{i}{N-1}\Delta q.
$$

This is a linear joint-space deformation of the existing path, not a new MoveIt path-planning request.

### 17.2 Vertical descent

The hover-to-grasp translation is 5 cm and is sampled with maximum Cartesian Z step:

$$
\Delta z_{\max}=0.10\ \mathrm{cm}.
$$

Therefore the nominal 5 cm descent contains 51 Cartesian poses including its endpoints.

Each interior pose is solved sequentially, seeded from the preceding solution, with regularized least-squares IK. Joint limits, FK position, FK rotation, and a maximum branch-drift check are enforced.

### 17.3 Lift and departure blend

The lift is exactly the solved descent joint path in reverse order. The remaining nominal departure is blended from the corrected hover toward its original path:

$$
q_i'=q_i+
\left(1-\frac{i}{N-1}\right)
(q_c-q_0).
$$

Again, this is a joint-space deformation rather than a new global path-planning query.

### 17.4 Collision-validation limitation

The patcher checks its existing robot/workcell collision function at each generated waypoint. The implementation explicitly notes that full per-step scene validation—other parts at their current poses, fixture, table, and parked other arm—is future work.

Therefore this patch-time collision check is not equivalent to the scan planner's namespaced MoveIt planning scene and dense state-validity checking.

## 18. Report and offline validation

The first patch writes a fresh scratch directory containing:

```text
motion.pkl
correction_report.json
```

The shell verifies:

- report status is `validated`;
- the corrected `motion.pkl` SHA-256 matches the report;
- exactly five pickup records exist;
- every pickup record reports `validation == "passed"`.

It then runs offline FK validation of the corrected hover, descent, grasp, and lift paths before presenting the hardware-execution gate.

## 19. Important discrepancy between reviewed and executed plans

The default script creates two distinct corrected plans:

1. a **reviewed plan** in `$SCRATCH`; and
2. an **executed plan** in `$EXEC_SCRATCH`.

The first patch receives:

```text
--approved-candidates <review-file>
```

and therefore uses the human-approved, manipulability/distance-ranked configurations.

**As of 2026-09-14, fixed** (see the superseded-banner near the top of this document): the
final ROS wrapper now also receives the approved-candidate JSON, via the `APPROVED_CANDIDATES`
env var passed by `03_corrected_plan.sh`, and forwards it to its own patch invocation. The
remainder of this section describes the *former* behavior for historical context.

Before the fix, the final ROS wrapper ran the patcher a second time without passing the
approved-candidate JSON. It regenerated `motion.pkl` independently in `$EXEC_SCRATCH` and
executed that second, independently-derived plan:

> The plan shown and approved in RViz was not guaranteed to contain the same corrected pickup
> configurations as the plan sent to the hardware executor.

### 19.1 IK selection used by the second/executed patch (now only a fallback)

Since the 2026-09-14 fix, this path only runs for a pickup that has no approved candidate in
the review file (e.g. `--no-preview-moveit`, or a diagnostic `--pickup` review that covered
only some pickups). When an approved candidate exists, the patcher uses the single FK/bounds
check described in the superseded-banner instead. Without an approved candidate,
`_resolve_pickup_q_least_motion` uses:

- 16 local seeds only;
- nominal plus 15 perturbations of $\pm0.15$ rad;
- three local IK restarts per seed;
- least-squares IK;
- regularization parameter 1.0;
- hard joint-limit and FK checks; and
- selection by minimum ordinary Euclidean joint distance from the nominal configuration.

The selected configuration is:

$$
q^*
=
\underset{q\in\mathcal{Q}_{\mathrm{FK-valid}}}{\arg\min}
\lVert q-q_{\mathrm{nominal}}\rVert_2.
$$

This execution-time selection does not use the 50/50 manipulability/distance review score.

The total Euclidean drift is advisory above $10^\circ$ and rejected above $25^\circ$:

$$
\lVert q^*-q_{\mathrm{nominal}}\rVert_2>25^\circ
\quad\Longrightarrow\quad
\text{abort}.
$$

Note that this is a norm of the complete seven-joint displacement vector; it is not a per-joint maximum.

## 20. Final execution order inside `03_corrected_plan.sh`

With default MoveIt preview enabled, the complete implemented order is (updated 2026-09-14
for the auto-accept + candidate-reuse change; see the superseded banner near the top):

1. Start RViz if an `/rviz2` node is not already present.
2. Combine left and right live board estimates into `fixture_pose_correction.json`.
3. Optionally zero the applied yaw.
4. Present the correction review gate.
5. Generate and rank corrected-pickup IK candidates.
6. CHOMP-plan each presented candidate for visualization only.
7. Auto-accept the top-ranked candidate per pickup (or obtain human y/n acceptance if
   `INTERACTIVE_MOVEIT=1`).
8. Write the hash-bound approved-candidate JSON.
9. Patch a first reviewed scratch `motion.pkl` using those approvals (single FK/bounds check
   per approved candidate, not a full candidate-set regeneration).
10. Verify its report, SHA-256, and five pickup records.
11. Run offline FK validation on that reviewed scratch plan.
12. Present the final hardware-execution gate.
13. Invoke `run_corrected_plan.sh` with `APPROVED_CANDIDATES` set to the same approved-candidate
    JSON from step 8.
14. Re-run the patcher into a separate execution scratch directory, **with** the approval JSON
    (falls back to the legacy 16-seed search only for a pickup missing from it).
15. Verify the second report and SHA-256.
16. Execute the second scratch plan using `fri_cartesian_impedance_plan_executor_node`.
17. Pass `--gripper` and `--yield` to the executor.

The `--yield` option affects the final FRI executor. It does not change scan-viewpoint sampling, IK ranking, diverse selection, or path planning.

## 21. Summary of the two IK ranking systems

The third column now splits in two: a pickup **with** an approved candidate (the normal case
since 2026-09-14) versus the legacy fallback for a pickup **without** one.

| Property | Scan-viewpoint IK | Corrected-pickup review IK | Execution, with approved candidate | Execution, fallback (no approved candidate) |
|---|---|---|---|---|
| Cartesian targets | Sampled camera-derived TCP viewpoints | Corrected grasp TCP pose | Corrected grasp TCP pose | Corrected grasp TCP pose |
| Target order | Descending viewpoint score $S_i$ | One pickup at a time | One pickup at a time | One pickup at a time |
| Seeds | Chained seed + 4 full-limit random | Continuation + 16 local + 64 Latin-hypercube | None (reuses the approved joint vector) | 16 local |
| Determinism | Seeds 42/43 | Seeds 0 and 20260907 | N/A | Seed 0 |
| Collision filtering | MoveIt IK plus `/check_state_validity` | Not part of numerical candidate score; preview CHOMP must plan | Patcher robot/workcell waypoint checks later | Patcher robot/workcell waypoint checks later |
| Branch score | Minimum $\lVert q-q_{\mathrm{seed}}\rVert_2$ | $0.5$ normalized inverse condition + $0.5$ normalized wrapped distance | N/A (identity: reused directly) | Minimum $\lVert q-q_{\mathrm{nominal}}\rVert_2$ |
| Manipulability used | No | Yes | Indirectly (candidate was ranked by it during review) | No |
| Human selection | No | Yes (auto-accepted by default; `--interactive`/`INTERACTIVE_MOVEIT=1` for y/n) | Yes — reuses the review's selection | No |
| Path planning | Straight joint path, then CHOMP | CHOMP preview only | Existing-path deformation plus sequential Cartesian IK | Existing-path deformation plus sequential Cartesian IK |

## 22. Primary implementation locations

### Fabrica-pdz orchestration and corrected-plan implementation

- `scripts/live_fixture_relocation/01_left_hold_lockon.sh`
- `scripts/live_fixture_relocation/02_right_move_lockon.sh`
- `scripts/live_fixture_relocation/03_corrected_plan.sh`
- `scripts/live_fixture_relocation/_lib.sh`
- `planning/tools/export_fixture_nominal_pose.py`
- `planning/tools/review_fixture_pickup_ik.py`
- `planning/patch_motion_for_fixture_correction.py`
- `planning/utils/fixture_correction_paths.py`
- `planning/robot/manipulability.py`

### fixture-relocation-scan implementation

- `~/fixture-relocation-scan/fixture_scan/plan_scan.py`
- `~/fixture-relocation-scan/fixture_scan/pipeline.py`
- `~/fixture-relocation-scan/fixture_scan/sampling.py`
- `~/fixture-relocation-scan/fixture_scan/orientation.py`
- `~/fixture-relocation-scan/fixture_scan/marker_visibility.py`
- `~/fixture-relocation-scan/fixture_scan/viewpoint_scoring.py`
- `~/fixture-relocation-scan/fixture_scan/ik_filter.py`
- `~/fixture-relocation-scan/fixture_scan/viewpoint_selection.py`
- `~/fixture-relocation-scan/fixture_scan/viewpoint_ordering.py`
- `~/fixture-relocation-scan/fixture_scan/trajectory_planning.py`
- `~/fixture-relocation-scan/fixture_scan/move_group_client.py`
- `~/fixture-relocation-scan/fixture_relocation_scan/scan_fixture.py`
- `~/fixture-relocation-scan/fixture_relocation_scan/fixture_tracker.py`

### Final ROS wrapper

- `~/franka_ros2_ws/src/lbr_fri_ros2_stack/lbr_demos/lbr_dual_arm/lbr_dual_arm_pdz_bringup/tools/run_corrected_plan.sh`

## 23. Findings that merit follow-up

1. ~~**Reviewed-versus-executed candidate mismatch:** the final wrapper repatches without the approved-candidate file, so the executed pickup IK goals may differ from the RViz-approved goals.~~
   **Fixed 2026-09-14** — see the superseded banner near the top of this document and
   [`../handoff_docs/live_fixture_relocation_moveit_autoaccept_and_candidate_reuse_handoff_2026-09-14.md`](../handoff_docs/live_fixture_relocation_moveit_autoaccept_and_candidate_reuse_handoff_2026-09-14.md).
2. **Trajectory-reselection index mismatch:** an inter-viewpoint path failure appears to drop the source viewpoint even though the code comment says to drop the destination. Still open.

Both were originally conclusions from the source implementation rather than assumptions about
intended behavior.

## 24. Proposed constrained camera-orientation optimization

The existing implementation points the optical axis directly at each marker and optimizes only camera roll. It can be generalized so the marker ray may lie anywhere inside a configurable viewing cone.

For camera position $p_c$, marker center $p_m$, and camera orientation $R$, define:

$$
r_m=\frac{p_m-p_c}{\lVert p_m-p_c\rVert_2},
\qquad
z_c(R)=R\begin{bmatrix}0&0&1\end{bmatrix}^{\mathsf T}.
$$

The optical-axis/ray constraint is:

$$
\theta_{\mathrm{ray}}(R,m)
=
\arccos\!\left(
\operatorname{clip}\left(z_c(R)^{\mathsf T}r_m,-1,1\right)
\right)
\leq\alpha,
$$

with a proposed default of:

$$
\alpha=30^\circ.
$$

The orientation can then minimize rotation from a reference orientation:

$$
R_i^*=
\underset{R\in SO(3),m}{\arg\min}
d_{SO(3)}(R_{\mathrm{ref}},R),
$$

subject to the ray constraint and all existing visibility constraints. The rotation distance is:

$$
d_{SO(3)}(R_1,R_2)=
\arccos\!\left(
\operatorname{clip}\!\left(
\frac{\operatorname{trace}(R_1^{\mathsf T}R_2)-1}{2},-1,1
\right)
\right).
$$

Possible reference modes are:

- `current`: the live camera orientation at the start of planning;
- `home`: the camera orientation obtained by FK at a configured home joint state; or
- `previous`: the preceding viewpoint in the final execution order.

A suitable YAML representation would be:

```yaml
orientation_optimization:
  max_marker_ray_angle_deg: 30.0
  reference_mode: current  # current | home | previous

  home_joint_positions:
    hold: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    move: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

  cone_radial_steps: 6
  cone_azimuth_steps: 24
  roll_steps: 72

  objective_weights:
    reference_rotation: 1.0
    optical_axis_error: 0.15
    marker_quality: 0.25
```

Minimizing rotation alone can place the marker at the edge of the allowed cone. A more robust objective also rewards marker quality and centering:

$$
J(R,m)=
w_Rd_{SO(3)}(R_{\mathrm{ref}},R)
+w_\theta\frac{\theta_{\mathrm{ray}}}{\alpha}
-w_MM(R,m)-w_AA(R,m).
$$

The `previous` reference should not mean the previous Fibonacci sample because sample-index order has no physical execution meaning. It should mean the previous viewpoint after selection and ordering. Since orientation affects IK and IK affects ordering, this creates a circular dependency. A practical implementation is iterative:

1. Optimize orientations relative to `current` or `home`.
2. Run IK, selection, and ordering.
3. Re-optimize selected orientations relative to the preceding ordered viewpoint.
4. Re-run IK and ordering.
5. Stop after convergence or a small fixed number of iterations.

## 25. Detailed meaning of the visibility metrics

### 25.1 Positive camera-frame corner depth

Pinhole projection uses:

$$
u=f_x\frac{x}{z}+c_x,
\qquad
v=f_y\frac{y}{z}+c_y.
$$

Every marker corner must satisfy:

$$
z>10^{-4}\ \mathrm{m}.
$$

The cases excluded by this condition are:

- $z<0$: the corner is behind the camera;
- $z=0$: projection divides by zero; and
- $0<z\leq10^{-4}$ m: projection is numerically unstable and physically irrelevant here.

The threshold $10^{-4}$ m is $0.1$ mm and acts as a numerical epsilon. All four corners are checked because a marker crossing the camera plane does not form a valid projectable ArUco quadrilateral. With normal camera distances of 0.30–0.65 m, this is primarily a defensive sanity check.

### 25.2 Optical-axis/ray angle

The metric is:

$$
\theta_{\mathrm{ray}}
=
\angle(\text{camera optical axis},\text{camera-to-marker-center ray}).
$$

Its interpretation is:

| Angle | Meaning |
|---:|---|
| $0^\circ$ | Marker center is exactly on the optical axis |
| Small positive angle | Marker is off-center but likely visible |
| Large angle | Marker approaches an image boundary or leaves the FOV |
| $90^\circ$ | Marker ray is perpendicular to the viewing direction |
| $180^\circ$ | Marker is directly behind the camera |

The current code accepts:

$$
\theta_{\mathrm{ray}}\leq30^\circ.
$$

Because the current look-at construction aligns the optical axis with the marker-center ray, this metric is normally approximately zero. The $30^\circ$ constraint becomes operationally important under the proposed cone-based orientation optimizer.

Ray angle does not by itself guarantee image containment. Focal length, image dimensions, marker size, direction of the offset, and marker orientation all matter. The projected-corner and FOV-margin gates must therefore remain.

### 25.3 Difference from incidence angle

Ray angle and marker incidence are different:

$$
\theta_{\mathrm{ray}}
=
\angle(\text{optical axis},\text{camera-to-marker ray}),
$$

$$
\theta_{\mathrm{inc}}
=
\angle(\text{camera-to-marker ray},\text{marker surface normal}).
$$

Ray angle measures image centering. Incidence measures how obliquely the marker surface is viewed. A marker can be centered while still being viewed at a severe grazing angle.

## 26. Reasoning behind the 8–28 pixel marker-size score

Projected size is the shortest of the four projected marker edges:

$$
s_{\mathrm{px}}=
\min_k\lVert c_{k+1}-c_k\rVert_2.
$$

Using the shortest edge conservatively penalizes perspective foreshortening. The score is:

$$
s_{\mathrm{size}}=
\operatorname{clip}_{[0,1]}\!\left(
\frac{s_{\mathrm{px}}-8}{28-8}
\right).
$$

This creates three regimes:

| Projected edge | Treatment |
|---:|---|
| $<8$ px | Hard rejection |
| $8$–$28$ px | Accepted with increasing quality |
| $\geq28$ px | Full projected-size credit |

The approximate pinhole relationship is:

$$
s_{\mathrm{px}}\approx\frac{fL}{Z}.
$$

For the documented rig values $f\approx436$ px and marker edge $L\approx0.027$ m:

$$
s_{\mathrm{px}}(0.50\ \mathrm{m})
\approx\frac{436\cdot0.027}{0.50}
\approx23.5\ \mathrm{px},
$$

$$
s_{\mathrm{px}}(0.65\ \mathrm{m})
\approx18.1\ \mathrm{px}.
$$

Thus, 28 px represents a strong but achievable observation, while 8 px is a permissive feasibility floor. These are engineering heuristics rather than detector guarantees. Motion blur, glare, focus, contrast, incidence, and sensor noise can make an 8 px marker unreliable. The thresholds should ideally be fitted from measured detection probability and reprojection error on the physical rig.

## 27. Joint limits and scan-IK tolerance

MoveIt's KDL plugin is joint-limit-aware and contains internal joint-limit clipping. The explicit post-check remains useful protection against numerical boundary overshoot, configuration mismatch, continuous-joint wrapping, plugin replacement, or unexpected joint conventions:

$$
q_j^{\min}-10^{-6}
\leq q_j\leq
q_j^{\max}+10^{-6}.
$$

The active dual-arm MoveIt configuration contains:

```yaml
kinematics_solver: kdl_kinematics_plugin/KDLKinematicsPlugin
kinematics_solver_search_resolution: 0.005
kinematics_solver_timeout: 0.005
```

The scan client additionally requests a per-call timeout of 0.05 seconds. These values are timing and redundant-joint search parameters, not Cartesian pose tolerances. The client's 8-second future-gather budget is a communication/wait budget.

The KDL numerical convergence epsilon is internal to the plugin and is not explicitly configured by this repository's `kinematics.yaml`.

The `/compute_ik` request supplies a single target pose rather than separate position and orientation tolerances. For this camera task, approximate targets can be supported by sampling a tolerance region or by using MoveIt pose constraints:

$$
\lVert p-p_{\mathrm{target}}\rVert_2\leq\epsilon_p,
$$

$$
d_{SO(3)}(R,R_{\mathrm{target}})\leq\epsilon_R.
$$

A conservative starting point would be:

```yaml
ik:
  target_position_tolerance_m: 0.005
  target_orientation_tolerance_deg: 3.0
```

After any approximate IK solution, the actual FK camera pose must be passed through marker projection, ray-angle, incidence, FOV-margin, TCP-height, and collision checks again. Otherwise the relaxed robot pose may no longer satisfy the camera task.

## 28. Using the unused IK-feasible candidates as trajectory fallbacks

The current trajectory planner receives only the selected viewpoint list, normally eight candidates. It does not receive the remaining IK-feasible pool. When a segment fails, it removes a selected viewpoint and reorders; it never inserts a replacement from the unused candidates.

`MAX_RESELECT = 3` therefore means three removal/reordering attempts, not three additional candidates from the original 200 samples.

Planning every transition between 200 points would be excessive. A complete directed graph could contain:

$$
200(199)=39{,}800
$$

transitions, and failed direct paths may invoke expensive CHOMP attempts. A better solution is lazy reserve use:

1. Retain every IK-feasible, unselected candidate.
2. If a selected segment fails, remove the offending destination.
3. Rank unselected replacements by quality, diversity, and connection cost.
4. Try cheap direct joint paths for several replacements.
5. Invoke CHOMP only for the best few candidates without a valid direct path.
6. Insert the best feasible replacement and reorder.
7. Stop on reserve exhaustion, wall-clock exhaustion, or a configurable replacement limit.

A replacement objective could be:

$$
J_i=
w_SS_i+w_\Delta\Delta_i
-w_q\lVert q_i-q_{\mathrm{failedSource}}\rVert_W.
$$

Suggested configuration:

```yaml
trajectory_fallback:
  max_replacements: 20
  use_all_ik_feasible_as_reserve: true
  replacement_policy: quality_diversity_connectivity
  try_straight_line_before_chomp: true
  chomp_candidates_per_failure: 3
  minimum_remaining_viewpoints: 5
```

This would use the already-computed IK reserve without globally path-planning every sampled position. It is also the appropriate place to correct the current source-versus-destination removal-index discrepancy.
