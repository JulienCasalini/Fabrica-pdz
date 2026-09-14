# Fixture-scan depth capture + offline point-cloud reconstruction — 2026-09-06 session handoff

Implements [`fixture_scan_depth_capture_plan.md`](fixture_scan_depth_capture_plan.md). Closes
open item 7 of
[`fixture_scanning_viewpoint_planner_session_2026-09-06_handoff.md`](fixture_scanning_viewpoint_planner_session_2026-09-06_handoff.md)
(§7g "point-cloud capture — NOT implemented").

Related: [`fixture_scanning_viewpoint_planner_test_protocol.md`](fixture_scanning_viewpoint_planner_test_protocol.md),
[`live_fixture_relocation_test_protocol.md`](live_fixture_relocation_test_protocol.md),
[`live_fixture_relocation_plan.md`](live_fixture_relocation_plan.md).

**One-line status:** coded and offline-verified; no hardware run yet. Diagnostic-only —
`fixture_pose_correction.json` (the sole real deliverable of the scan) is byte-for-byte
unchanged.

---

## 1. What this adds

The scan can now record what each wrist camera's depth sensor saw, one frame per viewpoint,
and reconstruct it offline into a point cloud per robot (plus a combined one) purely for
eyeballing the fixture geometry — is the board where we think it is, is the surrounding
scene sane. Nothing downstream reads the clouds.

Split cleanly in two:

- **Online (runs in the `vision` container, real robot):** grab + dump only. No filtering,
  no backprojection, no Open3D. Writes `<out-dir>/<arm>_depth_capture/frame_NNN.npz` +
  `manifest.json`.
- **Offline (host, `fabrica-kuka-pdz8` conda env):** `tools/build_scan_cloud.py` turns the
  `.npz` frames into `hold_pointcloud.ply` / `move_pointcloud.ply` / `both_pointcloud.ply`.

All code is in `~/fixture-relocation-scan/`.

---

## 2. Files

| File | State | What |
|---|---|---|
| `fixture_relocation_scan/depth_decode.py` | **new** | `img_to_numpy_depth` / `depth_to_meters` / `stamp_to_sec` (mirror Masterthesis-vision `multicam_grabber.py` — 16UC1 = mm, 32FC1 = m) + `DepthFrame` dataclass. Split out (not inlined) so it's unit-testable with **no ROS sourced** — same pattern as `scan_config.py` / `plan_inputs.py`. |
| `fixture_relocation_scan/fixture_tracker.py` | modified | `ArucoFixtureTracker(..., subscribe_depth=False)`. When true, subscribes `/realsense_{1,2}/camera/aligned_depth_to_color/image_rect` + its `camera_info` (aligned to color → that `camera_info`'s K is the right intrinsic). `grab_depth_frame() -> DepthFrame | None` (freshest depth + `T_base_flange` + `T_flange_cam`, **no backproject**). `get_latest_rgb_bgr()` + `_on_image` now caches the decoded BGR frame. Flange callback records its stamp. Default path (lock-on / report-only) untouched — no depth sub, no extra bus load. |
| `fixture_relocation_scan/scan_fixture.py` | modified | Deleted the dead `backproject_depth()` + the never-filled `clouds` block + `import open3d`. New `dwell_and_capture()` holds still `--dwell-s` (arm already stopped at the viewpoint), grabs `--depth-frames-per-viewpoint` frames (median-stacked, 0→NaN so dropout pixels are ignored), writes `frame_NNN.npz`. Called in **both** the `--scan-program` loop and the orbit loop. Writes `<arm>_depth_capture/manifest.json` (per-frame `dt_sync_s`, `depth_median_m`, `n_valid_px`, …). New flags below. Warns + continues if the depth stream is absent. |
| `tools/build_scan_cloud.py` | **new** | Offline reconstruction. Default pipeline = drop invalid + clip `[--z-min 0.05, --z-max 1.2]` m → pinhole backproject with the frame's own `K_depth` → **uniform downsample** `pts[::5]` (`--uniform-k`) → `T_base_cam = T_base_flange @ T_flange_cam` → per-arm concat → **voxel downsample** 3 mm (`--voxel-m`). Writes `<arm>_pointcloud.ply` + `_meta.json`; `--fixture-dir` also writes `both_pointcloud.ply` (`move` re-based into `hold`'s base by `p_hold − p_move` from `nominal_world_pose.json`). **numpy + scipy only** on the core path — see §4. Opt-in: `--roi`, `--sor`, `--median-blur`, `--view`. |
| `tests/test_depth_decode.py` | **new** | 5 checks: 16UC1 mm→m, 16UC1 row-padding, 32FC1 passthrough, bad-encoding raises, `stamp_to_sec`. |
| `tests/test_scan_cloud_backproject.py` | **new** | 6 checks: plane backproject residual < 1e-4 m, base-frame transform preserves the plane, ROI box, voxel centroid == exact mean, SOR removes flyers, PLY header + binary body roundtrip. |
| `tests/test_build_scan_cloud_smoke.py` | **new** | 2 checks: synthetic 2-frame capture dir → merged cloud lands on the plane in base frame, voxel shrinks the count, PLY non-empty; `--roi` / `--sor` run. |

### New `scan_fixture.py` CLI flags

| Flag | Default | Meaning |
|---|---|---|
| `--capture-depth` / `--no-capture-depth` | **on when the arm moves** | per-viewpoint depth dump |
| `--dwell-s` | `0.5` | hold-still time before each grab; **use `0.75` on the rig** (FRI cartesian-impedance settling) |
| `--depth-frames-per-viewpoint` | `1` | median-stack N frames per viewpoint to cut speckle |
| `--no-save-color` | (color on) | skip the `color_NNN.png` next to each `.npz` |
| `--capture-only-current` | — | no motion: one frame at the current pose, write it, exit (on-rig bus / frame-chain check) |

---

## 3. Verified this session (offline, no hardware)

- All 3 new test files pass (5 + 6 + 2 checks).
- The 6 pre-existing test files still pass (`test_fixture_scan_geometry` 6,
  `…selection_ordering` 5, `…scan_program` 1, `half_circle_waypoints`, `look_at_pose`,
  `aruco_board_pose_synthetic`).
- `python -m py_compile` clean on every touched module.
- End-to-end: a synthetic 2-arm capture dir (fronto-parallel plane, two flange poses per
  arm) through `build_scan_cloud.py --fixture-dir` → `hold_pointcloud.ply`,
  `move_pointcloud.ply`, `both_pointcloud.ply` with the correct **+0.8 m** `move`→`hold`
  re-basing, points on the plane to < 1 mm, voxel count < raw count.

---

## 4. Deviations from the plan

- **`build_scan_cloud.py` default pipeline simplified** (user direction): uniform
  `pts[::5]` + voxel downsample only. **ROI crop, statistical-outlier removal and median
  blur are opt-in** (`--roi` / `--sor` / `--median-blur`), off by default. Start simple;
  turn them on per-cloud if one looks noisy.
- **Core path is numpy + scipy, not Open3D.** The host's only Open3D (`~/.local`, 0.19.0)
  fails at `import open3d` — `open3d.visualization` → `dash` → missing `importlib_metadata`.
  So voxel-average (`np.floor` key + `np.add.at` centroid), statistical-outlier
  (`scipy.spatial.cKDTree`) and a binary-little-endian PLY writer are implemented directly.
  Open3D is imported **only** for `--view`, guarded; the `bagviz` conda env has a working
  build if you want it.
- **Depth decoders live in their own `depth_decode.py`** (imported by `fixture_tracker.py`),
  not mirrored inline — so they're covered by a ROS-free test.
- **No rclpy tracker test.** `grab_depth_frame()` is thin glue over the separately-tested
  decoders + the existing frame chain; the live check is `--capture-only-current` on the
  rig.
- **Bug found + fixed:** the first cut of the `move`→`hold` re-basing offset in
  `build_scan_cloud._base_to_base_offset` had the sign flipped (`p_move − p_hold`), which
  would place the `move` cloud ~1.6 m off in `both_pointcloud.ply`. Now `p_hold − p_move`.
  `scan_fixture.combine_into_correction` was **not** affected (different computation).

---

## 5. Test-protocol integration

[`fixture_scanning_viewpoint_planner_test_protocol.md`](fixture_scanning_viewpoint_planner_test_protocol.md):

- **Phase 0** — the offline check loop now also runs the 3 new test files.
- **Phase 2** — `ros2 topic hz` the two `aligned_depth_to_color/{image_rect,camera_info}`
  topics. If silent: relaunch RealSense with `align_depth.enable:=true`, or run Phase 6
  without `--capture-depth` (the correction doesn't need it).
- **Phase 6 / 7** — the container `scan_fixture.py` command gains
  `--capture-depth --dwell-s 0.75`; report `manifest.json` `n_frames` (expect 5–10).
- **Phase 8b (new)** — on the host: `build_scan_cloud.py --fixture-dir $FIXDIR` → the 3
  PLYs. Explicitly off the critical path — a failure here never blocks Phase 9. Read
  `*_pointcloud_meta.json` `n_points_final` + per-frame `dt_sync_s` to the user (a
  `dt_sync_s` > ~0.05 s ⇒ that frame's slice of the cloud is smeared).

[`live_fixture_relocation_test_protocol.md`](live_fixture_relocation_test_protocol.md)
(orbit fallback path) Phase 4 + wrap-up updated the same way.

---

## 6. Open items / next steps

| # | Item | Notes |
|---|---|---|
| 1 | **Hardware: bus sanity** | `scan_fixture.py --arm hold --capture-only-current` in the container. Open the `.npz` (`numpy.load`); check `depth_median_m` ≈ 0.3–0.5 m to the board and `dt_sync` < 0.05 s. Repeat `--arm move`. |
| 2 | **Hardware: capture runs** | Phase 6/7 of the viewpoint-planner protocol with `--capture-depth --dwell-s 0.75`, human at the e-stop. 5–10 `.npz` per arm. |
| 3 | **Host: reconstruct** | `build_scan_cloud.py --fixture-dir <plan>/fixture/`; inspect the 3 PLYs in MeshLab / CloudCompare (or `--view` under `bagviz`). |
| 4 | **`.npz` visibility** | The container writes `<arm>_depth_capture/` under its `$FIXDIR`. If that isn't the host's `$FIXDIR` (per `live-fixture-relocation-plan` the `vision` container has had no `~/Fabrica-pdz` mount at times), `docker cp` the dirs to the host before Phase 8b. Confirm the mount situation on the day. |
| 5 | **Tune `--dwell-s` / `--uniform-k` / `--voxel-m`** | After the first real cloud: if per-frame slices are smeared, raise `--dwell-s`; if the cloud is too sparse/dense, adjust `--uniform-k` (5 → 3 denser) / `--voxel-m`. If noisy, try `--median-blur 5`, then `--sor`, then `--roi`. |
| 6 | **Colour clouds** | `color_NNN.png` is saved by default; `build_scan_cloud.py` picks it up automatically. Drops to XYZ-only if any frame's PNG is missing. |

---

## 7. Key facts / gotchas

- **Aligned depth**: `aligned_depth_to_color/image_rect` is warped into the colour optical
  frame → its own `camera_info.K` is correct and the grid matches `color/image_rect`. The
  capture stores `K_depth` per frame anyway.
- **Depth encoding**: RealSense publishes `16UC1` (mm). `depth_decode` also handles
  `32FC1` (m). Anything else raises.
- **D405 min range ≈ 7 cm**: the +9 cm camera-ahead-of-TCP offset and the raised TCP floor
  keep the board ~0.3–0.5 m out. `--z-min 0.05` clips the near-field noise.
- **Package boundary**: the depth decoders are *mirrored* from Masterthesis-vision, not
  imported (same rule the tracker follows for QoS).
- **No container pip installs** (memory `pin-wheel-numpy-pin`). Online path needs only
  numpy + rclpy. Open3D stays host-only and `--view`-only.
- **Frame counts**: orbit branch = `2 radii × n_per_radius=5` (minus IK-skipped);
  scan-program branch = `len(viewpoints) − 1`. Both already 5–10.
