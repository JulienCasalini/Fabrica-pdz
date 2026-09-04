# Full port of `learning/` (IsaacGym RL) to KUKA iiwa7 + PDZ — Franka removed

Status: **not started** (design only). Written 2026-09-04 on branch
`dual-arm-kuka`, session `session_01HX9tLGSzwXcomuvpHcTQaE`.

Scope: **replace** Franka/Panda with KUKA iiwa7 + PDZ everywhere in `learning/`.
No `arm_type` switch, no dual-robot config, no Franka compatibility path. After
this port the `learning/` tree only knows KUKA. `planning/` keeps its
multi-arm branching; this document is about `learning/` only.

Related: [`rl_training_env_summary.md`](rl_training_env_summary.md) (what the RL
stack does today — update it at the end),
[`REPRODUCE_KUKA_PDZ8.md`](../REPRODUCE_KUKA_PDZ8.md).

**Execution:** the ordered, checkable task list is in
[`kuka_learning_pipeline_port_implementation.md`](kuka_learning_pipeline_port_implementation.md).
This document is the design rationale; that one is the work order. Phases 1–3 are
done on branch `kuka-learning-port`; the remaining Phase 4/5 work (and the
isolated‑conda‑env setup so it runs in `Fabrica-pdz`) is in
[`kuka_learning_pipeline_port_handoff.md`](kuka_learning_pipeline_port_handoff.md).

---

## 1. Decisions (fixed — no questions to answer before starting)

| # | Decision | Basis |
|---|---|---|
| D1 | Gripper is **`assets/pdz`** (0.8 cm ≈ 8 mm pad thickness). | Every KUKA log is named `kuka_pdz8_*`; `get_pdz_pad_thickness` returns 0.8 for the bare `pdz` type (`planning/robot/geometry.py:181`). If a run was actually planned with `pdz-14`, only the mesh dir + one travel constant change. |
| D2 | Arm links/joints keep KUKA names **verbatim from `assets/kuka/kuka.urdf`**: `lbr_link_0..7`, `lbr_A1..A7`. Gripper: `pdz_hand`, `pdz_left_finger`, `pdz_right_finger`, `pdz_fingertip_centered` (matches `planning/robot/sim_string.py`). | Consistency with the planning-side model; no `panda_*` strings survive. |
| D3 | Config keys renamed `franka_* → kuka_*`; `FabricaBase.yaml` holds KUKA values directly, no arm selector. | Single-target port. |
| D4 | Code identifiers renamed `franka → kuka` (`import_franka_assets`, `_reset_franka`, `franka_handle`, `franka_num_dofs`, …). | Same. |
| D5 | RL stays **single-arm**. The task spawns one arm; the "socket" part is static geometry, never a second arm. Planning's dual-arm KUKA is upstream and irrelevant here. | The Fabrica task has never had two arms (`rl_training_env_summary.md` §2–3). |
| D6 | DOF layout: 7 revolute (`lbr_A1..A7`) then 2 prismatic (`pdz_left_finger`, `pdz_right_finger`) = **9**, same count as panda(7)+fingers(2). The `dof_pos[:, 0:7]` / `[:, 7:9]` slices stay numerically correct; they are renamed (`arm_dof_pos`, `gripper_dof_pos` keep their names, comments updated). | KUKA iiwa7 is 7-DOF. |
| D7 | Preprocessing runs in **`fabrica-kuka-pdz8`**; training runs in **`isaacgym`**. Step 4's `urdfpy` dependency is deleted (see Phase 1) so the whole preprocessing script runs in one env. | `fabrica-kuka-pdz8` has `redmax_py`/networkx-3 but not `urdfpy`; `isaacgym` is the reverse. `urdfpy` is unmaintained and breaks on networkx ≥ 3. |
| D8 | First end-to-end green target: **`plumbers_block`**. Then `cooling_manifold`. Both are the deliverable. | Smallest assembly with a shipped KUKA plan (`logs/kuka_pdz8_*`). |

---

## 2. Why this is tractable

- KUKA iiwa7 = 7 revolute DOF; PDZ = 2 opposed prismatic fingers → **9 DOF,
  identical layout to the Franka the task assumes**. Every `0:7` / `7:9` slice
  survives unchanged.
- PDZ is a parallel-jaw gripper (`pdz_left_finger` / `pdz_right_finger`,
  per-finger stroke 3.2 cm — `geometry.py:177`, `sim_string.py:154`). The
  task's left/right-finger jacobian sum and `gripper_dof_pos` logic port
  directly; only the travel constant (0.032 vs 0.040 m) and finger axis
  (±x vs ±y) change.
- The RL controller is task-space OSC (`task_space_nullspace`) on the hand
  jacobian `[:, :, 0:6, 0:7]`; the policy outputs **position-only EE deltas**
  in a path-aligned frame. Nothing in action / observation / reward is
  arm-specific — only the impedance gains and the nullspace rest pose need
  retuning for iiwa inertia.
- The plug is rigidly welded to the gripper in the paper task
  (`FabricaFixPlugTaskAssemble`, `ATTACH_PLUG_TO_GRIPPER`), so PDZ finger
  dynamics fidelity barely matters for training.
- `planning/` already carries full KUKA kinematics (`get_kuka_arm_chain` with
  `rest_q`, `get_move_arm_pos('kuka')`, `get_assembly_center('kuka')`), and the
  preprocessing steps that import `planning.*` pick those up for free once the
  `'panda'` asserts are removed.

---

## 3. Blast radius

`franka`/`panda` reference counts (meshes that are simply deleted excluded):

| File | refs | role |
|---|---|---|
| `learning/assets/fabrica/urdf/fabrica_franka.urdf` | 66 | **deleted**, replaced by `fabrica_kuka.urdf` |
| `learning/assets/urdf/franka_description/**` | — | **deleted** |
| `learning/assets/fabrica/yaml/fabrica_asset_info_franka_table.yaml` | 4 | replaced by `fabrica_asset_info_kuka_table.yaml` |
| `learning/isaacgymenvs/tasks/fabrica/fabrica_base.py` | 49 | asset import, tensor slices, body binds |
| `learning/isaacgymenvs/tasks/fabrica/fabrica_env.py` | 46 | scene/actor setup, body-index lookups |
| `learning/isaacgymenvs/tasks/fabrica/fabrica_fixplug_env.py` | 79 | fixplug scene, weld, resets |
| `learning/isaacgymenvs/tasks/fabrica/fabrica_fixplug_base.py` | 11 | |
| `learning/isaacgymenvs/tasks/fabrica/fabrica_task_asset.py` | 13 | |
| `learning/isaacgymenvs/tasks/fabrica/fabrica_task_assemble.py` | 8 | |
| `learning/isaacgymenvs/tasks/fabrica/fabrica_fixplug_task_assemble.py` | 7 | |
| `learning/isaacgymenvs/tasks/fabrica/factory_control_fixplug.py` | 2 | |
| `learning/preprocessing/generate_franka_urdf_from_plan.py` | 25 | **renamed** `generate_kuka_urdf_from_plan.py` |
| `learning/preprocessing/prepare_isaac_plan_info.py` | 1 | the assert |
| `learning/preprocessing/prepare_isaac.sh` | 3 | step-4 args |
| `cfg/task/FabricaBase.yaml` / `FabricaEnv.yaml` | 7 | pose, rest DOF, urdf dir, friction |
| `cfg/task/FabricaFixPlugTaskAssemble.yaml` | 0 `franka` but panda-tuned gains + 7-vec nullspace target |
| `*.sh` train/eval helpers | 4 | comments / `--franka-dir` args |

~430 identifier hits, ~90% mechanical rename, concentrated in 4 task files +
1 URDF + 1 preprocessing script.

---

## 4. Phases

### Phase 1 — assets + URDF (2 days)

1. **Meshes → `learning/assets/`** (IsaacGym wants metres; planning meshes are
   cm — pre-scale `.obj` vertices by 0.01, as `prepare_isaac_assets.py` already
   does for parts):
   - `assets/kuka/{visual,collision}/link*.obj` →
     `learning/assets/urdf/kuka_description/meshes/{visual,collision}/`
   - `assets/pdz/{visual,collision}/*.obj` (base, d405, finger_left,
     finger_right) → `learning/assets/urdf/pdz_description/meshes/{visual,collision}/`
   - Delete `learning/assets/urdf/franka_description/` and
     `learning/assets/fabrica/mesh/fabrica_franka_table/`.
2. **`learning/assets/fabrica/urdf/fabrica_kuka.urdf`** — hand-author,
   structured like the old `fabrica_franka.urdf`:
   - Arm: `lbr_link_0..7`, `lbr_A1..A7` revolute; copy limits / axes / inertia
     from `assets/kuka/kuka.urdf`.
   - `pdz_hand` (meshes `base.obj` + `d405.obj`) fixed to `lbr_link_7` via
     `pdz_hand_joint`; its `<origin>` is the flange→gripper-base transform —
     derive from `planning/robot/sim_string.py::get_pdz_gripper_string` +
     `geometry.py::get_pdz_grasp_base_offset` and **verify against planning FK**
     (Phase 5, R1).
   - `pdz_left_finger` / `pdz_right_finger` prismatic, parent `pdz_hand`,
     opposed ±x axes, `<limit lower="0" upper="0.032">` (PDZ_JAW_TRAVEL 3.2 cm),
     meshes `finger_left.obj` / `finger_right.obj`.
   - `pdz_fingertip_centered` fixed dummy at the pad midpoint — this drives the
     `fingertip_centered_*` tensors, the OSC target, and the reward frame.
     Compute `<origin>` from PDZ pad geometry (**not** the panda 0.1034 m).
   - Joint order in the file: 7 arm joints first, then the 2 finger joints
     (D6).
3. **`fabrica_asset_info_kuka_table.yaml`** — copy the franka_table one, keep
   `table_depth` / `table_width` / `table_height`; drop franka-specific rows if
   any. `fabrica_base.py` reads `table_depth`/`table_width` from it.
4. Load-check the URDF with `yourdfpy` outside IsaacGym: 9 actuated DOF in
   order, tree rooted at `lbr_link_0`, all mesh paths resolve.

Deliverable: `fabrica_kuka.urdf` loads; 7 revolute + 2 prismatic, arm-first.

### Phase 2 — preprocessing (2 days)

Run everything in `fabrica-kuka-pdz8`.

| File | Change |
|---|---|
| `prepare_isaac.sh` | Step 4 call → `generate_kuka_urdf_from_plan.py --plan-info-dir plan_info --kuka-dir fabrica_kuka`. Update the echo strings. No new CLI args — the pipeline is KUKA-only now. |
| `prepare_isaac_assets.py` | none (part meshes). |
| `prepare_isaac_pair_yaml.py` | none — already fixed this session (`_nx_compat` + `os.makedirs`). |
| `prepare_isaac_plan_info.py` | Delete the `arm_type == 'panda'` assert. Replace with `assert grasps['arm'] == 'kuka' and grasps['gripper'].startswith('pdz'), grasps` and keep `assert not has_ft_sensor['move'] and not has_ft_sensor['hold']` (the task has no FT channel). `get_assembly_center`, `get_arm_chain`, `arm_chain.active_from_full` already handle `'kuka'`. |
| `prepare_isaac_plan_info_batch.py` | none. |
| `generate_franka_urdf_from_plan.py` → **`generate_kuka_urdf_from_plan.py`** | (a) **remove `urdfpy`** — replace `URDF.load` + `robot.link_fk` FK with `planning.robot.util_arm.get_arm_chain('kuka', motion_type='move').forward_kinematics(arm_q_full)`; (b) parent link / FK link `panda_hand` → `pdz_hand`; (c) finger-position map: panda `0.0 + 0.04·min(open_ratio+0.1, 1)` → `0.032·clamp(open_ratio, 0, 1)` (or reuse `geometry.get_pdz_finger_states`); (d) base-pose keys `franka_pos`/`franka_euler` → `kuka_pos`/`kuka_euler`; (e) `update_finger_joints` regex targets `panda_finger_joint{1,2}` → `pdz_{left,right}_finger`; (f) `inject_object_to_urdf(..., "panda_hand", ...)` → `"pdz_hand"`. |
| `generate_urdf.py` / `generate_yaml.py` | none (part meshes). |

Deliverable: in `fabrica-kuka-pdz8`,
`bash learning/preprocessing/prepare_isaac.sh kuka_pdz8_cm_isaac` runs all 6
steps and writes
`learning/isaacgymenvs/tasks/fabrica/data/plan_info/plumbers_block.pkl` +
`learning/assets/fabrica/urdf/fabrica_kuka/plumbers_block_<plug>_<socket>.urdf`
carrying KUKA joint values.

### Phase 3 — task code rename + rebind (3 days)

Mechanical `franka → kuka` / `panda_* → {lbr_*, pdz_*}` across the 9 task
files. Do it as one reviewable sweep, then fix what the rename can't:

**3a. Identifier rename** (`fabrica_base.py`, `fabrica_env.py`,
`fabrica_fixplug_env.py`, `fabrica_fixplug_base.py`, `fabrica_task_asset.py`,
`fabrica_task_assemble.py`, `fabrica_fixplug_task_assemble.py`,
`factory_control_fixplug.py`):

| Old | New |
|---|---|
| `import_franka_assets` | `import_kuka_assets` |
| `_reset_franka` | `_reset_kuka` |
| `franka_asset(s)` `franka_handle(s)` `franka_pose` `franka_options` `franka_shape_props` `franka_num_dofs` `franka_actor_ids_sim*` `franka_gripper_width_max` `franka_collisions` `franka_table` | `kuka_*` |
| body binds `'panda_hand'` / `'panda_leftfinger'` / `'panda_rightfinger'` / `'panda_fingertip_centered'` | `'pdz_hand'` / `'pdz_left_finger'` / `'pdz_right_finger'` / `'pdz_fingertip_centered'` |
| `franka_file = "fabrica_franka.urdf"` | `"fabrica_kuka.urdf"` |
| `"../../assets/fabrica/yaml/fabrica_asset_info_franka_table.yaml"` | `..._kuka_table.yaml` |
| `disable_franka_collisions` (cfg) | `disable_kuka_collisions` |

**3b. Rename can't fix:**

| File:line | Fix |
|---|---|
| `fabrica_base.py:84`, `fabrica_fixplug_env.py:48` `flip_visual_attachments = True` | panda `.obj` need it; KUKA/PDZ `.obj` exported from `assets/` almost certainly do not. Set `False`; confirm visually in the asset task (Phase 5). |
| `fabrica_base.py:213-257` DOF slices | numerically fine (D6). Add `assert self.num_dofs == 9, self.num_dofs` right after `get_env_dof_count`. Update the `# for Franka arm (not gripper)` comment. |
| `fabrica_base.py` jacobian slices `0:6, 0:7` | fine (7-DOF arm). |
| `fabrica_env.py:285` `self.kuka_num_dofs = get_actor_dof_count(...)` | dynamic — fine. |
| `factory_control_fixplug.py` / `tasks/factory/factory_control.py` `generate_ctrl_signals` | task-space OSC; grep for a literal `7` that should be `num_arm_dof` — the arm-dof count is read from tensor shape, so expect no change. Gains handled in 3c. |
| task registry `learning/isaacgymenvs/tasks/__init__.py` | task names (`FabricaFixPlugTaskAssemble`) are unchanged — the robot is an implementation detail now. Leave as-is. |

**3c. Config** (`cfg/task/FabricaBase.yaml`, `FabricaEnv.yaml`,
`FabricaFixPlugTaskAssemble.yaml`):

| Key | Old (panda) | New (KUKA) — source |
|---|---|---|
| `env.kuka_pos` (was `franka_pos`) | `[0.454, 0.1975, -0.00495]` | `get_move_arm_pos('kuka')` (cm→m) re-expressed in the Isaac world frame (origin at `assembly_center`). |
| `env.kuka_euler` | `[0, 0, -1.5596]` | `get_move_arm_euler('kuka')`. |
| `env.kuka_rest_dof_pos` | panda rest 7-vec | `get_kuka_arm_chain(...).rest_q` = `[0, 0.2, 0, -1.6, 0, π-1.8, 0]` (`util_arm.py:51`). |
| `FabricaEnv.yaml env.kuka_urdf_dir` | `fabrica_franka` | `fabrica_kuka`. |
| `env.kuka_friction` | `1.0` | keep; revisit on slip. |
| `env.palm_to_finger_dist` | `0.1034` (panda) | PDZ flange→pad-midpoint distance (same value used for `pdz_fingertip_centered` `<origin>` in the URDF — keep them equal). |
| `FabricaFixPlugTaskAssemble.yaml ctrl.task_space_nullspace.default_dof_pos_tensor` | panda 7-vec | KUKA `rest_q`. |
| `ctrl.*.task_prop_gains / task_deriv_gains / kp_null / kd_null / gripper_*_gains` | panda-tuned | Phase 4. |

Deliverable: `python train.py task=FabricaTaskAsset
task.env.assemblies=["plumbers_block"]` (in `isaacgym`) spawns the KUKA holding
the plug at rest, SDFs generate, no index/shape errors.

### Phase 4 — controller / dynamics tuning (2 days, iterative)

OSC gains in `FabricaFixPlugTaskAssemble.yaml` were tuned for panda inertia;
iiwa7 links are heavier and the arm is longer.

1. From the panda values, run
   `task=FabricaFixPlugTaskAssemble task.env.if_eval=True task.env.openloop=True`
   (scripted straight-line approach, policy ignored) on `plumbers_block`.
2. Watch: EE tracking lag, nullspace drift off `rest_q`, finger-contact
   jitter, sim blow-ups (`FabricaBase.yaml sim.physx` —
   `max_depenetration_velocity`, `num_position_iterations`).
3. Tune translational `task_prop_gains` and `kd_null` first; keep
   `task_deriv_gains ≈ 2·sqrt(kp)`. Consider raising `kuka_options.armature`
   (currently `0.01`) for the iiwa.
4. Pass: open-loop `insertion_successes` on `plumbers_block` in the ballpark of
   the panda open-loop baseline (record both numbers).

### Phase 5 — validation ladder (1 day)

| # | Check | Pass |
|---|---|---|
| R1 | **URDF ↔ planning FK.** For a shipped grasp `arm_q` from `grasps.pkl`, FK of `pdz_fingertip_centered` in `fabrica_kuka.urdf` vs `planning.robot.util_arm.get_gripper_pos_quat_from_arm_q` for the same grasp. | agree < 1 mm / < 1° |
| R2 | KUKA preprocessing end-to-end (`prepare_isaac.sh kuka_pdz8_cm_isaac` in `fabrica-kuka-pdz8`). | plan_info pkl written, `path` shape `(10, 7)`; per-plug URDFs written |
| R3 | Asset spawn (`task=FabricaTaskAsset ... assemblies=["plumbers_block"]`). | KUKA + welded plug at rest, no NaN, SDFs cached |
| R4 | Open-loop eval (`task=FabricaFixPlugTaskAssemble openloop=True if_eval=True`). | plug tracks the disassembly path; `deviation` metric low |
| R5 | Short train (`max_iterations=200 numEnvs=256`). | reward rises, `insertion_successes > 0` |
| R6 | Full specialist (`train_assembly_specialist.sh`) on `plumbers_block`, then `cooling_manifold`. | success rate comparable to the panda specialist |

R1 is the single highest-value check — a wrong flange/fingertip transform
silently shifts the reward frame and every later rung still "passes" while
training learns the wrong pose.

---

## 5. Risks

| Risk | Mitigation |
|---|---|
| Flange→`pdz_hand` or `pdz_hand`→`pdz_fingertip_centered` transform wrong in the hand-authored URDF. | R1. Do not proceed past Phase 1 until R1 is green. |
| `flip_visual_attachments` / mesh winding mismatch → inverted collision meshes → sim explosions. | Set `False` for KUKA, eyeball in the asset task, check `assets/kuka/kuka.urdf` for an axis/scale convention. |
| iiwa limits (A2/A4/A6 ±2.08 rad) tighter than panda on some axes; a shipped grasp `arm_q` sits near a limit → OSC nullspace fights it. | The assembled pose is feasible by construction (planning solved IK within iiwa limits — that's what `grasps.pkl` holds). Only the *approach* is at risk; watch Phase 4 open-loop. |
| `SequenceOptimizer` / `sample_path` assume something panda-ish. | Reviewed: both key off grasp objects and graph `path` arrays, not arm/gripper type. Covered by R2. |
| Curriculum / path-guided socket reset (`_reset_socket:344`, commented out) behaves differently for KUKA. | Out of scope — disabled for panda too. |
| `factory_control` hides a hardcoded 7/9. | 3b grep; expected clean. If found, replace with `num_arm_dof`. |

---

## 6. Effort

| Phase | Est. |
|---|---|
| 1 — assets + URDF | 2 d |
| 2 — preprocessing | 2 d |
| 3 — task rename + rebind + config | 3 d |
| 4 — controller tuning | 2 d |
| 5 — validation | 1 d |
| **Total** | **~10 working days** to `plumbers_block` + `cooling_manifold` specialists |

---

## Appendix A — DOF / body layout after the port

```
actuated DOF:   0    1    2    3    4    5    6    |  7                8
joint:          lbr_A1 .. lbr_A7  (revolute)       |  pdz_left_finger  pdz_right_finger  (prismatic)
code slice:     arm_dof_pos = dof_pos[:, 0:7]         gripper_dof_pos = dof_pos[:, 7:9]

bodies bound by name (renamed from panda_* → pdz_*):
  pdz_hand                -> PDZ base + D405 camera
  pdz_left_finger         -> PDZ left pad
  pdz_right_finger        -> PDZ right pad
  pdz_fingertip_centered  -> fixed dummy at pad midpoint (OSC target + reward frame)
```

## Appendix B — PDZ vs Panda finger constants

| | Panda | PDZ (`assets/pdz`) | source |
|---|---|---|---|
| per-finger stroke | 0.04 m | 0.032 m | `PDZ_JAW_TRAVEL`, `geometry.py:177` |
| pad thickness | — | 8 mm (`pdz`) / 14 mm (`pdz-14`) | `get_pdz_pad_thickness` |
| bare-finger closed gap | — | 2.8 mm | `PDZ_BARE_FINGER_GAP` |
| finger axis | ±y | ±x | `sim_string.py:177-181` |
| open→pos map (step 4) | `0.04·min(open_ratio+0.1, 1)` | `0.032·clamp(open_ratio, 0, 1)` | `generate_*_urdf_from_plan.py:273` |

## Appendix C — file inventory

**Delete:** `learning/assets/fabrica/urdf/fabrica_franka.urdf`,
`learning/assets/urdf/franka_description/`,
`learning/assets/fabrica/mesh/fabrica_franka_table/`,
`learning/assets/fabrica/yaml/fabrica_asset_info_franka_table.yaml`.

**New:** `learning/assets/fabrica/urdf/fabrica_kuka.urdf`;
`learning/assets/urdf/kuka_description/meshes/**`;
`learning/assets/urdf/pdz_description/meshes/**`;
`learning/assets/fabrica/yaml/fabrica_asset_info_kuka_table.yaml`;
`learning/preprocessing/generate_kuka_urdf_from_plan.py` (renamed);
generated: `learning/assets/fabrica/urdf/fabrica_kuka/*.urdf`,
`learning/isaacgymenvs/tasks/fabrica/data/plan_info/*.pkl`.

**Modified:** the 9 `tasks/fabrica/*.py` files; `cfg/task/FabricaBase.yaml`,
`FabricaEnv.yaml`, `FabricaFixPlugTaskAssemble.yaml`;
`learning/preprocessing/prepare_isaac.sh`, `prepare_isaac_plan_info.py`,
`prepare_isaac_plan_info_batch.py`; `environment-kuka-pdz8.yml` (+`matplotlib`,
`tqdm`); `train_assembly_*.sh` / `eval_*.sh` (comment/arg cleanup);
`docs/rl_training_env_summary.md` (final).

**Already done this session** (unrelated to KUKA, unblocks step 2):
`learning/preprocessing/_nx_compat.py` (new, cross-networkx-version pickle
loader); `prepare_isaac_pair_yaml.py` (+`_nx_compat`, +`os.makedirs`);
`prepare_isaac_plan_info.py` (`_nx_compat` for `precedence.pkl` / `tree_opt.pkl`
— the `arm_type` assert is still there, Phase 2 removes it).
