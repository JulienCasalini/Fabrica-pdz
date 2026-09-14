# Fixture-scan depth capture + offline point-cloud reconstruction — implementation plan

Companion to [`live_fixture_relocation_implementation_plan.md`](live_fixture_relocation_implementation_plan.md)
and [`fixture_scanning_viewpoint_planner_session_2026-09-06_handoff.md`](fixture_scanning_viewpoint_planner_session_2026-09-06_handoff.md).

Goal: run each arm through its scan **once**, dwell 0.5 s at every waypoint, grab one
depth frame per waypoint (5–10 frames per arm), and dump them raw. A **separate offline
script** filters each frame, backprojects it, transforms it into the arm base frame,
merges the 5–10 frames into one point cloud, and voxel-averages it. The merged
`<arm>_pointcloud.ply` is **diagnostic only** — for visual inspection in Open3D / MeshLab.
Nothing downstream consumes it; the only real output of the scan stays
`fixture_pose_correction.json`, whose path is untouched.

---

## 1. Current state (verified in code)

| Fact | Location |
|---|---|
| `ArucoFixtureTracker` subscribes RGB / CameraInfo / flange-pose only; no depth. | `fixture_relocation_scan/fixture_tracker.py:123-125` |
| `scan_fixture.backproject_depth()` exists, is never called. | `fixture_relocation_scan/scan_fixture.py:114-131` |
| `run_single_arm_scan` sets `clouds = []` and never appends → no `<arm>_pointcloud.ply` is written (both the `--scan-program` branch and the orbit branch). | `scan_fixture.py:191-222` |
| Each viewpoint already ends with `rclpy.spin_once(tracker, timeout_sec=0.5)` — a 0.5 s dwell hook already exists. | `scan_fixture.py:198, 209` |
| Explicit `NOTE`: depth backprojection deferred to "hardware-session time". | `scan_fixture.py:210-213` |
| Depth **is** on the bus: `/realsense_{1,2}/camera/aligned_depth_to_color/image_rect` + `.../camera_info`. Aligned to color → shares the color rectified pixel grid; its own `camera_info.K` is the correct intrinsic. | `Masterthesis-vision/.../camera_registry_realsense.py:42-59` |
| Depth encoding `16UC1` (mm) or `32FC1` (m). Decoders `_img_to_numpy_depth` / `_depth_to_meters` exist. | `Masterthesis-vision/src/perception/ros/multicam_grabber.py:34-66` |
| Package boundary: mirror Masterthesis-vision helpers, don't import them (same rule the tracker follows for QoS). | `fixture_tracker.py:21-24` |
| `open3d`, `opencv-python`, `numpy`, `scipy` already in the package requirements. | `~/fixture-relocation-scan/requirements.txt` |

Frame counts already land in the 5–10 range: orbit branch = `2 radii × n_per_radius=5`
(minus IK-skipped); scan-program branch = `len(viewpoints) − 1`.

---

## 2. Design principles

1. **Online = grab + dump only.** The scan node does no filtering, no backprojection, no
   Open3D. It writes one self-describing `.npz` per waypoint plus a `manifest.json`. This
   preserves the node's charter ("read-only past board lock-on") and keeps a failed depth
   stream from ever aborting a run that still produces a board pose.
2. **All reconstruction is offline**, in a new `tools/build_scan_cloud.py`, re-runnable
   any number of times against the dumped frames with different filter settings.
3. **Additive.** New behaviour is behind `--capture-depth` (default on only when motion is
   active). `--no-motion` / `--report-only` paths are byte-for-byte unchanged.
4. **"Averaged" = voxel-centroid merge.** Points from different viewpoints that fall in the
   same 3 mm voxel collapse to their centroid (`voxel_down_sample`), then a statistical
   outlier pass. No explicit ICP / TSDF — the wrist-camera hand-eye + flange pose are
   trusted, exactly as the board-pose chain already trusts them.

---

## 3. Online changes

### 3a. `fixture_relocation_scan/fixture_tracker.py`

Add an **optional** depth path (off by default so lock-on-only / report-only add no bus load):

```python
CAMERA_DEPTH_TOPICS = {
    "realsense_1": ("/realsense_1/camera/aligned_depth_to_color/image_rect",
                    "/realsense_1/camera/aligned_depth_to_color/camera_info"),
    "realsense_2": ("/realsense_2/camera/aligned_depth_to_color/image_rect",
                    "/realsense_2/camera/aligned_depth_to_color/camera_info"),
}
```

- Mirror `_img_to_numpy_depth(msg)` and `_depth_to_meters(raw, encoding)` from
  `multicam_grabber.py:34-66` as module-level helpers, with a "mirrors …, do not import
  (package boundary)" comment.
- `__init__(..., subscribe_depth=False)`: when true, `create_subscription` for the depth
  Image + depth CameraInfo on `QOS_SENSOR_DATA_LOW_LATENCY`.
- `_on_depth(msg)` → store `(msg, stamp_s)`; `_on_depth_info(msg)` → store `K_depth` (3×3).
- New accessor:

  ```python
  def grab_depth_frame(self):
      """Freshest synchronized depth capture, or None if any input is missing.
      Does NOT backproject."""
      if self._depth_msg is None or self._K_depth is None or self._latest_flange_T is None:
          return None
      raw = _img_to_numpy_depth(self._depth_msg)
      return DepthFrame(
          depth_raw=raw,
          depth_m=_depth_to_meters(raw, self._depth_msg.encoding),
          encoding=self._depth_msg.encoding,
          K_depth=self._K_depth.copy(),
          T_base_flange=self._latest_flange_T.copy(),
          T_flange_cam=self._T_flange_cam.copy(),
          stamp_depth=self._depth_stamp_s,
          stamp_flange=self._flange_stamp_s,   # add: record stamp in _on_flange_pose
      )
  ```

  `DepthFrame` = a small `@dataclass` in this module (no Open3D).
- Also stamp `_on_flange_pose` so `dt_sync = |stamp_depth − stamp_flange|` can be recorded.

### 3b. `fixture_relocation_scan/scan_fixture.py`

- **Delete** `backproject_depth()` (moves to the offline script) and the dead
  `clouds = [] … if clouds:` block.
- `ArucoFixtureTracker(..., subscribe_depth=capture_depth)` in `run_single_arm_scan`.
- New helper:

  ```python
  def dwell_and_capture(tracker, cap_dir, vp_index, marker_id, T_base_board,
                        dwell_s=0.5, n_frames=1, save_color=True):
      """Spin the tracker for dwell_s (arm holding still), grab n_frames depth
      frames, median-stack if n_frames>1, write frame_{i:03d}.npz (+ optional
      color_{i:03d}.png). Warn and return None if depth is unavailable."""
  ```

  `.npz` payload: `depth_raw`, `depth_m`, `encoding`, `K_depth`, `T_base_flange`,
  `T_flange_cam`, `T_base_board`, `stamp_depth`, `stamp_flange`, `dt_sync`,
  `vp_index`, `marker_id`, `arm`.
- Call it in **both** loops, replacing the bare `rclpy.spin_once(tracker, 0.5)`:
  - `--scan-program` branch (`scan_fixture.py:193-198`)
  - orbit branch (`scan_fixture.py:201-213`), after `motion.move_arm_to_joints`
- Accumulate the returned records; after the loop write
  `<out_dir>/<arm>_depth_capture/manifest.json`:
  `{arm, cam_id, plan, nominal_pose_path, extrinsics_path, config, board_pose_used,
    dwell_s, n_frames_per_vp, frames: [ per-frame {file, vp_index, marker_id, dt_sync,
    depth_min_m, depth_median_m, n_valid_px} ]}`.
- New CLI flags:
  - `--capture-depth / --no-capture-depth` (default: on when motion is active)
  - `--dwell-s` (default `0.5`; allow `0.75–1.0` — FRI cartesian-impedance may not fully
    settle in 0.5 s)
  - `--depth-frames-per-viewpoint N` (default `1`; `>1` → median-stack for denoise)
  - `--save-color / --no-save-color` (default: on — enables colored clouds + debug)
  - `--capture-only-current` debug mode: init tracker with `subscribe_depth=True`, no
    motion, grab **one** frame at the current pose into `<arm>_depth_capture/`, exit.
    Lets the depth wiring be validated on the real bus before any motion run.
- Update the module docstring step 3 ("… backproject depth to points at each waypoint")
  to "… dwell and dump one depth frame per waypoint for offline reconstruction".

### 3c. No new container installs

Online path needs only numpy + rclpy + the mirrored decoders. Do **not** `pip install`
anything in the vision container (see memory `pin-wheel-numpy-pin`). Open3D is used only by
the host-side offline script under `fabrica-kuka-pdz8`.

---

## 4. Offline post-processing script — `~/fixture-relocation-scan/tools/build_scan_cloud.py`

Runs on the **host** in `fabrica-kuka-pdz8` (Open3D lives here). No ROS.

### Inputs
- `--capture-dir <path>/<arm>_depth_capture/` — one arm, or
- `--fixture-dir <plan>/fixture/` — auto-discovers `hold_depth_capture/` and
  `move_depth_capture/` and does both, plus the combined cloud.

### Per-frame pipeline
1. Load `.npz` → `depth_m`, `K_depth`, `T_base_flange`, `T_flange_cam`, `T_base_board`.
2. **Image-space pre-filter**
   - clip to `[--z-min 0.05, --z-max 1.2]` m (D405 usable range); drop `0 / NaN / inf`
   - optional `--median-blur K` (cv2, guarded import) to cut speckle
   - optional `--decimate S` (pixel stride, default 2) to thin before merge
3. **Backproject** (pinhole, `K_depth`) → points in the camera optical frame
   (the old `backproject_depth` math, moved here).
4. **To arm base frame**: `T_base_cam = T_base_flange @ T_flange_cam`;
   `p_base = (T_base_cam[:3,:3] @ p_cam.T).T + T_base_cam[:3,3]`.
5. Attach color from `color_{i:03d}.png` if present (aligned depth → same grid).
6. **ROI crop** around the board (removes table / far wall / other arm):
   box centred on `T_base_board[:3,3]`, half-extent `--roi-half-xy 0.40` m,
   `--roi-z -0.05 0.50` m. `--no-roi` disables.
7. Append to the arm's running point list.

### Per-arm merge
8. `voxel_down_sample(--voxel-m 0.003)` — the "averaging".
9. `remove_statistical_outlier(nb_neighbors=20, std_ratio=2.0)`.
10. Optional `estimate_normals` (`--normals`) for nicer inspection.
11. Write `<arm>_pointcloud.ply` (arm base frame) + `<arm>_pointcloud_meta.json`
    (`n_frames`, `n_points_raw`, `n_points_after_voxel`, filter params, bbox,
    per-frame `dt_sync`, min/median depth).

### Combined (both arms)
12. Transform `move`'s cloud from `lbr_two_link_0` into `hold`'s / world frame using the
    fixed base-to-base translation from `nominal_world_pose.json` — the same offset logic
    `combine_into_correction` already uses (`scan_fixture.py:246-253`). Write
    `both_pointcloud.ply`. Visual inspection only.

### CLI
```
build_scan_cloud.py --fixture-dir <plan>/fixture/ [--view]
build_scan_cloud.py --capture-dir <plan>/fixture/hold_depth_capture/ [--view]
  --z-min 0.05 --z-max 1.2 --voxel-m 0.003 --decimate 2
  --roi-half-xy 0.40 --roi-z -0.05 0.50 --no-roi
  --median-blur 5 --normals --no-color
  --view    # open3d.visualization.draw_geometries at the end
```
Deps: numpy, open3d (both in `requirements.txt`); cv2 optional (guarded).

---

## 5. Tests

Add under `~/fixture-relocation-scan/tests/` (plain scripts, `fabrica-kuka-pdz8`):

- **`test_scan_cloud_backproject.py`** — synthetic tilted plane at a known pose + known
  `K`, known `T_base_flange`, `T_flange_cam` → backproject + base transform →
  assert every point lies on the plane in base frame (residual < 1 mm) and the recovered
  normal matches.
- **`test_build_scan_cloud_smoke.py`** — hand-write a 2-frame capture dir (synthetic
  depth of the same plane from two flange poses) → run `build_scan_cloud` →
  assert PLY non-empty, all points inside ROI, merged plane normal recovered, voxel count
  < raw count.
- **`test_tracker_grab_depth_frame.py`** — tiny rclpy publisher emits one `16UC1` Image +
  depth CameraInfo + PoseStamped → `ArucoFixtureTracker(subscribe_depth=True)` →
  `grab_depth_frame()` returns a populated `DepthFrame`; returns `None` before all three
  arrive.

Existing 11 offline tests must stay green (no import of `scan_fixture` from the geometry
side — `plan_inputs.py` boundary).

---

## 6. Hardware run procedure (the "run each robot once")

1. Bring up rig + vision container + `move_group_ns` per
   [`live_fixture_relocation_sim_quickstart.md`](live_fixture_relocation_sim_quickstart.md)
   and the 2026-09-05 handoff. SRDF finger-pair fix is now permanent — nothing extra to
   re-apply.
2. Confirm depth is live:
   `ros2 topic hz /realsense_1/camera/aligned_depth_to_color/image_rect`
   (and `realsense_2`).
3. `scan_fixture.py --arm hold --capture-only-current` → open the written `.npz`,
   sanity-check `depth_median_m` (expect ~0.3–0.5 m to the board) and `dt_sync` (< 50 ms).
4. **Human at the e-stop.** `scan_fixture.py --arm hold [--scan-program hold.json]
   --capture-depth --dwell-s 0.75`. Parks the other arm, approaches, locks on, averages
   the board pose, then dwells + dumps one depth frame at each of 5–10 waypoints into
   `<out_dir>/hold_depth_capture/`. Board pose + `fixture_pose_correction` inputs unchanged.
5. Repeat `--arm move`.
6. Offline on the host: `build_scan_cloud.py --fixture-dir <plan>/fixture/ --view`
   → `hold_pointcloud.ply`, `move_pointcloud.ply`, `both_pointcloud.ply`.
7. Inspect. Diagnostic only — nothing downstream reads the PLYs.

---

## 7. Risks / notes

- **Aligned-depth grid**: `aligned_depth_to_color/image_rect` is warped into the color
  optical frame; its own `camera_info.K` is the right intrinsic and the grid matches
  `color/image_rect` (registry comment confirms). Still capture `K_depth` per run rather
  than assuming equality with the RGB K.
- **Settling**: 0.5 s dwell may be short for FRI cartesian-impedance. Default `--dwell-s`
  0.5 to match the ask, but 0.75–1.0 recommended for the real run; record `dt_sync` and
  flag frames > ~50 ms in the manifest.
- **D405 min range ~7 cm**: the +9 cm camera-ahead-of-TCP offset + raised TCP floor keep
  the board ~0.3–0.5 m out (in range). Clip anything nearer than `--z-min` as noise.
- **Depth stream absent**: `grab_depth_frame()` returns `None` → warn, skip the frame,
  keep scanning. A run with a board pose and zero depth frames is still a success.
- **`clouds`/PLY removal in `scan_fixture.py`** is safe — nothing imports
  `backproject_depth` and no output file references `<arm>_pointcloud.ply` today.
- **No container pip installs** (memory `pin-wheel-numpy-pin`); Open3D is host-only.

---

## 8. File-change summary

| File | Change |
|---|---|
| `fixture_relocation_scan/fixture_tracker.py` | + optional depth/depth-info subs, mirrored decoders, `DepthFrame`, `grab_depth_frame()`, flange stamp |
| `fixture_relocation_scan/scan_fixture.py` | − `backproject_depth` + dead `clouds` block; + `dwell_and_capture`, capture in both loops, `manifest.json`, CLI flags, `--capture-only-current` |
| `tools/build_scan_cloud.py` | **new** — offline filter → backproject → base-frame → merge → voxel-average → PLY (+ combined) |
| `tests/test_scan_cloud_backproject.py` | **new** |
| `tests/test_build_scan_cloud_smoke.py` | **new** |
| `tests/test_tracker_grab_depth_frame.py` | **new** |
| `docs/fixture_scan_depth_capture_plan.md` | this file |

---

## 9. Implementation status — 2026-09-06

**Done and offline-verified** (no hardware). All code in `~/fixture-relocation-scan/`.

| File | State |
|---|---|
| `fixture_relocation_scan/depth_decode.py` | **new** — `img_to_numpy_depth` / `depth_to_meters` / `stamp_to_sec` (mirror `multicam_grabber.py`) + `DepthFrame` dataclass. Split out (not inlined in `fixture_tracker.py`) so it's unit-testable with no ROS sourced — same rationale as `scan_config.py` / `plan_inputs.py`. |
| `fixture_relocation_scan/fixture_tracker.py` | `ArucoFixtureTracker(..., subscribe_depth=False)`; `_on_depth` / `_on_depth_info`; flange stamp; `grab_depth_frame()` → `DepthFrame | None`; `get_latest_rgb_bgr()`; `_on_image` now caches the decoded BGR frame. |
| `fixture_relocation_scan/scan_fixture.py` | − `backproject_depth()` + dead `clouds` block + `import open3d`. + `dwell_and_capture()`, `_capture()` in **both** loops, `<arm>_depth_capture/manifest.json`, `--capture-depth/--no-capture-depth` (default on when moving), `--dwell-s` (0.5), `--depth-frames-per-viewpoint` (1), `--no-save-color`, `--capture-only-current`. |
| `tools/build_scan_cloud.py` | **new** — offline: load `.npz` → clip/blur/decimate → pinhole backproject → `T_base_cam` → ROI crop → **numpy** voxel-average + **scipy cKDTree** statistical-outlier + binary-PLY writer. `--both` also emits `both_pointcloud.ply` (move shifted into hold's base frame). |
| `tests/test_depth_decode.py` | **new** — 5 checks (16UC1 mm→m, row-padding, 32FC1, bad encoding, stamp). |
| `tests/test_scan_cloud_backproject.py` | **new** — 6 checks (plane backproject residual <1e-4 m, base-frame transform, ROI box, voxel centroid, SOR flyer removal, PLY roundtrip). |
| `tests/test_build_scan_cloud_smoke.py` | **new** — 2 checks (2-frame synthetic capture dir → merged cloud on the plane, voxel shrink, PLY non-empty; ROI vs `--no-roi`). |

**Deviations from §3–5:**
- **`build_scan_cloud.py` default pipeline simplified** (user direction, 2026-09-06): per
  frame = drop invalid + z-clip → pinhole backproject → **uniform downsample `[::5]`**
  (`--uniform-k`, default 5) → base-frame transform; per arm = concatenate → **voxel
  downsample** (`--voxel-m`, default 3 mm). ROI crop, statistical-outlier removal and
  median blur are kept but **opt-in** (`--roi`, `--sor`, `--median-blur`), off by default.
  Still exactly 3 outputs: `hold_pointcloud.ply`, `move_pointcloud.ply`,
  `both_pointcloud.ply` (move re-based into hold's frame by `p_hold − p_move`; the first
  cut had this offset sign-flipped — fixed).
- **`build_scan_cloud.py` core path is numpy + scipy, not Open3D.** The host's only Open3D
  (`~/.local`, 0.19.0) has a broken `open3d.visualization` import (`dash` →
  `importlib_metadata` missing), so `import open3d` fails at module load. Voxel-average
  (`np.floor` key + `np.add.at` centroid), statistical-outlier (`scipy.spatial.cKDTree`)
  and a binary-little-endian PLY writer are implemented directly. Open3D is now an
  **optional** `--view` dependency only, guarded.
- **Depth decoders live in `depth_decode.py`**, imported by `fixture_tracker.py` — not
  mirrored inline as §3a first said.
- **No rclpy tracker test.** `grab_depth_frame()` is thin glue over the
  separately-tested decoders + the existing frame chain; a live `rclpy` publisher test
  belongs in the hardware session (`--capture-only-current` is the on-rig check).

**Verified:** all 3 new test files pass; the 6 pre-existing test files still pass
(`test_fixture_scan_geometry` 6, `…selection_ordering` 5, `…scan_program` 1,
`half_circle_waypoints`, `look_at_pose`, `aruco_board_pose_synthetic`); end-to-end
`build_scan_cloud.py --fixture-dir` on a synthetic 2-arm capture dir → per-arm PLY + meta
+ combined PLY with the correct −0.8 m base offset.

**Wired into the hardware test routine:** `docs/fixture_scanning_viewpoint_planner_test_protocol.md`
— Phase 2 checks the `aligned_depth_to_color/*` topics, Phase 6/7 pass
`--capture-depth --dwell-s 0.75`, new **Phase 8b** runs `build_scan_cloud.py --fixture-dir`
on the host → the 3 PLYs. `docs/live_fixture_relocation_test_protocol.md` (orbit fallback
path) Phase 4 updated the same way.

**Not done (hardware session):** the real `--capture-only-current` bus check, the two
`--capture-depth` scan runs, and `build_scan_cloud.py` on the real frames.
