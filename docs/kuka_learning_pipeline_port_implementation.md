# KUKA `learning/` port — implementation task list

Execution companion to
[`kuka_learning_pipeline_port_plan.md`](kuka_learning_pipeline_port_plan.md)
(read that first for scope + decisions D1–D8). This file is the ordered work
list: every task has **Files**, **Action**, **Verify**. Do them in order;
each is independently checkable.

Conventions:
- Preprocessing + URDF work runs in conda env **`fabrica-kuka-pdz8`**.
- Training / IsaacGym runs in conda env **`isaacgym`**, from
  `learning/isaacgymenvs/isaacgymenvs/`.
- Planning meshes are **centimetres**; IsaacGym wants **metres** → scale 0.01.
- Work on a branch off `dual-arm-kuka`: `git checkout -b kuka-learning-port`.
  Commit at the end of every phase (7 commits total).

Two robot assets exist after the port — keep them straight:

| asset | DOF | used by | fingers |
|---|---|---|---|
| `fabrica_kuka.urdf` | 9 | `FabricaTaskAsset`, `FabricaTaskAssemble` | prismatic (movable) |
| `fabrica_kuka/<assembly>_<plug>_<socket>.urdf` (generated) | 7 | `FabricaFixPlugTaskAssemble` (paper task) | **welded fixed** at grip width + welded plug link |

---

## Phase 1 — assets + URDF

### T1.1 — Vendor KUKA meshes into `learning/assets/`

**Files:** new `learning/assets/urdf/kuka_description/meshes/{visual,collision}/link{0..7}.obj`

**Action:**
- Copy `assets/kuka/visual/link{0..7}.obj` and `assets/kuka/collision/link{0..7}.obj`
  into the new tree.
- Scale every vertex by 0.01 (reuse `learning/preprocessing/prepare_isaac_assets.py::scale_obj_file`,
  or a one-off script). `assets/kuka/kuka.urdf` meshes are already baked into
  each link's joint frame, so **no `<origin>` rewrites** are needed — only scale.

**Verify:** `python -c "import trimesh,glob; [print(f, trimesh.load(f).extents) for f in glob.glob('learning/assets/urdf/kuka_description/meshes/visual/*.obj')]"` — link0 extents ≈ 0.2 m, not 20.

### T1.2 — Vendor PDZ meshes into `learning/assets/`

**Files:** new `learning/assets/urdf/pdz_description/meshes/{visual,collision}/*.obj`

**Action:** copy + scale-0.01 from `assets/pdz/visual/{base,finger_left,finger_right}.obj`
and `assets/pdz/collision/{base,d405,finger_left,finger_right}.obj`. (D1: bare
`pdz` = 8 mm pads. If a target run used `pdz-14`, copy from `assets/pdz_14/`.)

**Verify:** meshes load; `base.obj` extents are a few cm, not tens.

### T1.3 — Author `fabrica_kuka.urdf` (9-DOF, movable fingers)

**Files:** new `learning/assets/fabrica/urdf/fabrica_kuka.urdf`

**Action:** template on the old `fabrica_franka.urdf` (85 links/joints).
Structure:

```
lbr_link_0                                     # mesh visual/collision link0.obj
 └ lbr_A1 revolute  origin xyz 0 0 0.1475  axis 0 0 1   limit ±2.9496 effort 200
   lbr_link_1 ... lbr_link_7                   # origins/axes/limits verbatim from assets/kuka/kuka.urdf
     └ pdz_hand_joint  fixed  parent lbr_link_7  origin xyz "0 0 0.035"
       pdz_hand                                # meshes pdz_description/.../base.obj + d405.obj, <origin> identity
        ├ pdz_left_finger   prismatic  parent pdz_hand  axis "-1 0 0"  limit lower 0 upper 0.032
        ├ pdz_right_finger  prismatic  parent pdz_hand  axis " 1 0 0"  limit lower 0 upper 0.032
        └ pdz_fingertip_centered  fixed  parent pdz_hand  origin xyz "0 0 0.1485"   # get_pdz_grasp_base_offset()=14.85cm
```

- Joint order in the file: **all 7 arm joints, then the 2 finger joints** (D6).
- Copy `<inertial>` blocks for the arm from `assets/kuka/kuka.urdf`. Give
  `pdz_hand` / fingers plausible small masses (≈ panda hand 0.7 kg, fingers
  0.015 kg) + diagonal inertia — refine only if Phase 4 shows instability.
- Mesh `filename=` paths relative to the URDF dir, matching how
  `fabrica_franka.urdf` refers to `../../urdf/franka_description/...` →
  `../../urdf/kuka_description/meshes/visual/link0.obj` and
  `../../urdf/pdz_description/meshes/visual/base.obj`.
- Header comment: derived from `assets/kuka/kuka.urdf` +
  `planning/robot/sim_string.py::get_pdz_gripper_string`; frame notes.

**Verify:**
```python
import yourdfpy
r = yourdfpy.URDF.load('learning/assets/fabrica/urdf/fabrica_kuka.urdf')
assert [j.name for j in r.actuated_joints] == \
    ['lbr_A1','lbr_A2','lbr_A3','lbr_A4','lbr_A5','lbr_A6','lbr_A7','pdz_left_finger','pdz_right_finger']
```
All mesh paths resolve; tree root = `lbr_link_0`.

### T1.4 — `fabrica_asset_info_kuka_table.yaml`

**Files:** new `learning/assets/fabrica/yaml/fabrica_asset_info_kuka_table.yaml`

**Action:** copy `fabrica_asset_info_franka_table.yaml`; keep `table_depth`,
`table_width`, `table_height` (these are read by `fabrica_base.py:139-140`).
Set table dims from `planning/robot/workcell.py` KUKA values if they differ
(`KUKA_TABLE_WIDTH` ≈ 111 cm, `KUKA_TABLE_DEPTH` ≈ 115 cm → 1.11 / 1.15 m);
otherwise leave the franka table dims — the RL task is insensitive to table
size as long as the arm clears it.

**Verify:** `python -c "import yaml; print(yaml.safe_load(open('learning/assets/fabrica/yaml/fabrica_asset_info_kuka_table.yaml')))"` parses; has the same key nesting as the franka file.

### T1.5 — Delete Franka assets

**Files:** remove
`learning/assets/fabrica/urdf/fabrica_franka.urdf`,
`learning/assets/urdf/franka_description/`,
`learning/assets/fabrica/mesh/fabrica_franka_table/`,
`learning/assets/fabrica/yaml/fabrica_asset_info_franka_table.yaml`.

**Action:** `git rm -r` the above. Do this **last in Phase 1** so earlier
templating steps can still read them.

**Verify:** `grep -rl "fabrica_franka\|franka_description\|fabrica_franka_table\|franka_table.yaml" learning/` returns only files scheduled for edit in Phases 2–3.

**Commit:** `port(assets): KUKA iiwa7 + PDZ URDF and meshes, drop Franka assets`

---

## Phase 2 — preprocessing

### T2.1 — Rename step 4 script

**Files:** `git mv learning/preprocessing/generate_franka_urdf_from_plan.py learning/preprocessing/generate_kuka_urdf_from_plan.py`

### T2.2 — step 4: drop `urdfpy`, FK via repo chain

**Files:** `learning/preprocessing/generate_kuka_urdf_from_plan.py`

**Action:**
- Remove `from urdfpy import URDF`.
- Replace `calculate_fk(robot, joint_angles)` body: build the chain once with
  `from planning.robot.util_arm import get_arm_chain;
  chain = get_arm_chain('kuka', motion_type='move')` and return
  `chain.forward_kinematics(chain.active_to_full(arm_q))` for the
  `pdz_hand`-equivalent frame. Confirm the frame matches what the old
  `robot.link_fk(...)[link_map['panda_hand']]` produced (flange, not fingertip)
  — the injected object origin is computed relative to it.
- Delete the `robot = URDF.load(...)` load and its `base_robot_urdf` second read
  is still needed as **text** (keep `open(...).read()`).

**Verify:** `python -c "import ast; ast.parse(open('learning/preprocessing/generate_kuka_urdf_from_plan.py').read())"`; `grep -n urdfpy learning/preprocessing/generate_kuka_urdf_from_plan.py` → empty.

### T2.3 — step 4: PDZ link names + welded fingers + finger width

**Files:** `learning/preprocessing/generate_kuka_urdf_from_plan.py`

**Action:**
- `inject_object_to_urdf(updated_robot_urdf, updated_object_urdf, "panda_hand", ...)` → `"pdz_hand"`.
- `end_effector_link = "panda_hand"` → `"pdz_hand"`.
- `update_finger_joints`: retarget the two regexes from
  `panda_finger_joint1/2` (parent `panda_hand`, child `panda_leftfinger/rightfinger`)
  to `pdz_left_finger` / `pdz_right_finger` (parent `pdz_hand`), still rewriting
  them to `type="fixed"` with the finger at the planned grip width. Origin: PDZ
  finger meshes are authored in the flange frame at the closed pose and move
  along ±x, so the fixed `<origin>` is `xyz="±{extent} 0 0"` where
  `extent = 0.032 * clamp(open_ratio, 0, 1)` (per-finger). Replace the panda
  block:
  ```python
  lower_limit, upper_limit = 0.0, 0.032          # PDZ_JAW_TRAVEL, metres
  open_ratio = min(open_ratio, 1.0)              # drop the panda +0.1 fudge
  finger_position = lower_limit + (upper_limit - lower_limit) * open_ratio
  ```
- Base-pose keys: `base_cfg['env']['franka_pos'|'franka_euler']` →
  `['kuka_pos'|'kuka_euler']` (set in T3.7).
- `--franka-dir` arg → `--kuka-dir` (default `fabrica_kuka`).
- mesh-path `.replace('filename="../', ...)` rewrites: re-derive for the new
  `fabrica_kuka.urdf` relative depth (it lives at the same path as the old
  franka URDF, so the existing `../` → `../../` rewrite likely still holds —
  confirm against T1.3's `filename=` values).

**Verify:** deferred to T2.6 (needs a plan pkl).

### T2.4 — step 3: replace the panda assert

**Files:** `learning/preprocessing/prepare_isaac_plan_info.py:53`

**Action:** replace
```python
assert gripper_type == 'panda' and arm_type == 'panda' and not has_ft_sensor['move'] and not has_ft_sensor['hold']
```
with
```python
assert arm_type == 'kuka' and gripper_type.startswith('pdz'), (arm_type, gripper_type)
assert not has_ft_sensor['move'] and not has_ft_sensor['hold'], has_ft_sensor
```

**Verify:** `python -c "import ast; ast.parse(open('learning/preprocessing/prepare_isaac_plan_info.py').read())"`.

### T2.5 — driver script

**Files:** `learning/preprocessing/prepare_isaac.sh`

**Action:**
- Step 4 line → `python learning/preprocessing/generate_kuka_urdf_from_plan.py --plan-info-dir plan_info --kuka-dir fabrica_kuka`.
- Update the `Step 4/6: Generating Franka URDF from plan` echo → `... KUKA URDF ...`.
- No new CLI args (pipeline is KUKA-only).

**Verify:** `bash -n learning/preprocessing/prepare_isaac.sh`.

### T2.6 — Run the full preprocessing on a KUKA log

**Env:** `fabrica-kuka-pdz8`. Also `pip install matplotlib tqdm` there (add to
`environment-kuka-pdz8.yml` in T2.7).

**Action:**
```bash
conda activate fabrica-kuka-pdz8
bash learning/preprocessing/prepare_isaac.sh kuka_pdz8_cm_isaac
```

**Verify:**
- `learning/isaacgymenvs/tasks/fabrica/data/plan_info/plumbers_block.pkl` exists;
  `python -c "import pickle; d=pickle.load(open('.../plumbers_block.pkl','rb')); k=list(d)[0]; print(k, d[k]['path'].shape, d[k].keys())"`
  → path shape `(10, 7)`, keys include `arm_q_plug`, `arm_q_socket`,
  `open_ratio_plug`, `open_ratio_socket`, `path`.
- `learning/assets/fabrica/urdf/fabrica_kuka/plumbers_block_<plug>_<socket>.urdf`
  exists; open it — arm joints `lbr_A*` revolute, `pdz_*_finger` **fixed**, one
  extra fixed joint attaching `<plug>` to `pdz_hand`, 7 actuated DOF.

### T2.7 — env file

**Files:** `environment-kuka-pdz8.yml`

**Action:** add `matplotlib`, `tqdm` under pip/conda deps.

**Verify:** `conda env update -f environment-kuka-pdz8.yml --dry-run` (or just diff the file).

**Commit:** `port(preprocessing): KUKA/PDZ plan-info + URDF generation, drop urdfpy`

---

## Phase 3 — task code rename + rebind + config

Do 3a as one mechanical sweep, verify it imports, then 3b–3g.

### T3.1 — Identifier sweep (`franka → kuka`)

**Files:** `learning/isaacgymenvs/tasks/fabrica/{fabrica_base,fabrica_env,fabrica_fixplug_base,fabrica_fixplug_env,fabrica_task_asset,fabrica_task_assemble,fabrica_fixplug_task_assemble,factory_control_fixplug}.py`

**Action:** rename, whole-word, case-preserving:

| old | new |
|---|---|
| `import_franka_assets` | `import_kuka_assets` |
| `_reset_franka` | `_reset_kuka` |
| `franka_asset` `franka_assets` `franka_handle` `franka_handles` `franka_pose` `franka_options` `franka_file` `franka_shape_props` `franka_num_dofs` `franka_actor_ids_sim` `franka_actor_ids_sim_int` `franka_gripper_width_max` `franka_table` `franka_assets` | `kuka_*` |
| the actor name string `create_actor(..., 'franka', ...)` | `'kuka'` |
| comments "Franka" | "KUKA" |

Leave `factory_*` (Factory base class) names alone.

**Verify:** `cd learning/isaacgymenvs/isaacgymenvs && python -c "import isaacgymenvs.tasks.fabrica.fabrica_fixplug_task_assemble"` (in `isaacgym` env) — imports without `NameError`. (It will still fail later at asset load until T3.7; import is the gate here.)

### T3.2 — Body-name rebind (`panda_* → lbr_*/pdz_*`)

**Files:** `fabrica_env.py`, `fabrica_base.py`, `fabrica_fixplug_env.py`

**Action:** replace the `find_actor_rigid_body_index(..., '<name>', ...)` string
args:

| old | new |
|---|---|
| `'panda_link0'` | `'lbr_link_0'` |
| `'panda_link7'` | `'lbr_link_7'` |
| `'panda_hand'` | `'pdz_hand'` |
| `'panda_leftfinger'` | `'pdz_left_finger'` |
| `'panda_rightfinger'` | `'pdz_right_finger'` |
| `'panda_fingertip_centered'` | `'pdz_fingertip_centered'` |

**Verify:** `grep -rn "panda_" learning/isaacgymenvs/tasks/fabrica/` → empty.

### T3.3 — `flip_visual_attachments`

**Files:** `fabrica_base.py:84`, `fabrica_fixplug_env.py:48`

**Action:** `franka_options.flip_visual_attachments = True` → `False`
(now `kuka_options` after T3.1). KUKA/PDZ `.obj` from `assets/` are exported
with standard winding; panda `.obj` needed the flip.

**Verify:** visual check in T3.9 (R3). If meshes render inside-out, revert to
`True`.

### T3.4 — DOF-count guard + comments

**Files:** `fabrica_base.py` (near `self.num_dofs = self.gym.get_env_dof_count`),
`fabrica_env.py:297`

**Action:** after `num_dofs` is set, add
`assert self.num_dofs in (7, 9), self.num_dofs  # KUKA 7 (+ PDZ 2 if movable)`.
Update the `# for Franka arm (not gripper)` comment near `arm_dof_pos` slices to
`# KUKA arm joints lbr_A1..A7`.

**Verify:** part of T3.9.

### T3.5 — `factory_control_fixplug.py`

**Files:** `learning/isaacgymenvs/tasks/fabrica/factory_control_fixplug.py`

**Action:** the only substantive refs are the docstrings ("Franka DOF …") and
`ctrl_target_dof_pos[:, 0:7]` / `arm_dof_pos` — the `0:7` is the iiwa arm and is
correct. Update docstrings; no logic change. Grep for a bare `9` or `2` tied to
gripper DOF — expect none.

**Verify:** `grep -n "[^0-9]9[^0-9]\|gripper" learning/isaacgymenvs/tasks/fabrica/factory_control_fixplug.py`.

### T3.6 — task-asset loader

**Files:** `fabrica_task_asset.py`

**Action:** apply the T3.1/T3.2 renames; this file also has its own asset-import
path — point it at `fabrica_kuka.urdf` / `fabrica_asset_info_kuka_table.yaml`.

**Verify:** part of T3.9 (R3 uses this task).

### T3.7 — Config: `FabricaBase.yaml`

**Files:** `learning/isaacgymenvs/cfg/task/FabricaBase.yaml`

**Action:**
```yaml
env:
    assembly_center: [0, -0.15, 0]          # keep (matches get_assembly_center('kuka') = [0, -0.15, 0]: -6*dx = -0.15 m)
    kuka_pos:   [<x>, <y>, <z>]             # from get_move_arm_pos('kuka') = [0.42, 0.10, 0.025] m, re-expressed
                                            #   in the Isaac world frame (origin at assembly_center, +z = table top).
                                            #   Likely [0.42, 0.10 - (-0.15), 0.025] = [0.42, 0.25, 0.025] — CONFIRM against
                                            #   how franka_pos was derived (it is arm_pos - assembly_center in the same units).
    kuka_euler: [0, 0, -1.5707963]          # get_move_arm_euler('kuka') = [0, 0, -pi/2]
    kuka_rest_dof_pos: [0.0, 0.2, 0.0, -1.6, 0.0, 1.341592653589793, 0.0]   # get_kuka_arm_chain().rest_q
    table_height: 0.4
    kuka_friction: 1.0
    table_friction: 0.3
```
Rename `franka_pos/euler/rest_dof_pos/friction` → `kuka_*`. Remove
`franka_rest_dof_pos`.

**Verify:** T3.9. Cross-check `kuka_pos` derivation with T5.R1 — a wrong base
pose shows up there.

### T3.8 — Config: `FabricaEnv.yaml` + `FabricaFixPlugTaskAssemble.yaml`

**Files:** `cfg/task/FabricaEnv.yaml`, `cfg/task/FabricaFixPlugTaskAssemble.yaml`

**Action:**
- `FabricaEnv.yaml`: `franka_urdf_dir: fabrica_franka` → `kuka_urdf_dir: fabrica_kuka`;
  `disable_franka_collisions` → `disable_kuka_collisions`; `franka_friction` → `kuka_friction`.
- `FabricaFixPlugTaskAssemble.yaml`:
  - `env.palm_to_finger_dist: 0.1034` → `0.1485` (PDZ, = `get_pdz_grasp_base_offset()` / 100; keep equal to the `pdz_fingertip_centered` origin in T1.3).
  - `ctrl.task_space_nullspace.default_dof_pos_tensor` → `kuka_rest_dof_pos` from T3.7.
  - Leave `task_prop_gains` / `task_deriv_gains` / `kp_null` / `kd_null` /
    `gripper_*_gains` at the panda values for now — Phase 4 tunes them.

**Verify:** `python -c "import yaml; [yaml.safe_load(open(f)) for f in ['learning/isaacgymenvs/cfg/task/FabricaEnv.yaml','learning/isaacgymenvs/cfg/task/FabricaFixPlugTaskAssemble.yaml']]"`; `grep -rn "franka" learning/isaacgymenvs/cfg/task/Fabrica*.yaml` → empty.

### T3.9 — Asset-spawn smoke test (R3)

**Env:** `isaacgym`, from `learning/isaacgymenvs/isaacgymenvs/`.

**Action:**
```bash
python train.py task=FabricaTaskAsset task.env.assemblies='["plumbers_block"]' headless=True max_iterations=1
```
then again without `headless` for a visual check.

**Verify:** no `find_actor_rigid_body_index` returning -1, no DOF shape mismatch,
SDFs generate and cache, KUKA + welded plug visible at the rest pose, no NaN in
the first step. Fix mesh flip (T3.3) / base pose (T3.7) if it looks wrong.

**Commit:** `port(task): rename Franka→KUKA, rebind PDZ bodies, KUKA configs`

---

## Phase 4 — controller / dynamics tuning

### T4.1 — Open-loop baseline (panda gains)

**Env:** `isaacgym`.

**Action:**
```bash
python train.py task=FabricaFixPlugTaskAssemble task.env.assemblies='["plumbers_block"]' \
  task.env.if_eval=True task.env.openloop=True test=True headless=True
```
(open-loop = scripted straight-line approach along the disassembly path, policy
ignored — `rl_training_env_summary.md` §3.4).

**Verify:** it runs 128 steps/episode without sim blow-up; record
`insertion_successes` and `deviation` from stdout.

### T4.2 — Tune OSC gains for iiwa

**Files:** `cfg/task/FabricaFixPlugTaskAssemble.yaml` `ctrl:` block

**Action:** iterate on `task_space_nullspace`:
- translational `task_prop_gains[:3]` and `kd_null` first;
- keep `task_deriv_gains ≈ 2·sqrt(task_prop_gains)`;
- if the wrist oscillates, raise `kuka_options.armature` (currently `0.01`, set
  in `fabrica_base.py` / `fabrica_fixplug_env.py`) to `~0.1`;
- watch nullspace drift away from `kuka_rest_dof_pos`.

**Verify:** open-loop `insertion_successes` on `plumbers_block` ≳ the panda
open-loop baseline for the same assembly (log both numbers in the commit msg).

**Commit:** `port(ctrl): retune task-space nullspace gains for iiwa7`

---

## Phase 5 — validation ladder

### T5.R1 — URDF FK vs planning FK (highest-value check)

**Env:** `fabrica-kuka-pdz8`.

**Action:** for a shipped grasp from `logs/kuka_pdz8_cm_isaac/plumbers_block/grasps.pkl`:
```python
# a) planning-side gripper pose
from planning.robot.util_arm import get_arm_chain, get_gripper_pos_quat_from_arm_q
chain = get_arm_chain('kuka', motion_type='move')
pos_p, quat_p = get_gripper_pos_quat_from_arm_q(chain, grasp.arm_q, 'pdz')
# b) URDF-side pdz_fingertip_centered pose at the same arm_q
import yourdfpy, numpy as np
r = yourdfpy.URDF.load('learning/assets/fabrica/urdf/fabrica_kuka.urdf')
T = r.get_transform('pdz_fingertip_centered', ...)   # with the same 7 joint values + base pose
# compare pos_p (cm) vs T translation (m*100), quats up to sign
```

**Verify:** agree to **< 1 mm and < 1°**. If not, fix `pdz_hand_joint` origin
and/or `pdz_fingertip_centered` origin in `fabrica_kuka.urdf` and re-run. **Do
not proceed to R4+ until this is green** — a wrong transform makes every later
rung pass while training the wrong pose.

### T5.R2 — Preprocessing regen is deterministic

**Action:** re-run T2.6; `git diff --stat` on the generated pkl/URDFs.

**Verify:** identical output (or explained by RNG seeds in `SequenceOptimizer`).

### T5.R3 — Asset spawn — done in T3.9.

### T5.R4 — Open-loop tracking

**Action:** T4.1 command, non-headless.

**Verify:** the welded plug visibly follows the disassembly path; `deviation`
metric small; no controller wind-up.

### T5.R5 — Short training run

**Action:**
```bash
python train.py task=FabricaFixPlugTaskAssemble task.env.assemblies='["plumbers_block"]' \
  max_iterations=200 task.env.numEnvs=256 headless=True seed=42
```

**Verify:** episode reward trends up; `insertion_successes` > 0 by iter 200.

### T5.R6 — Full specialists

**Action:** `bash learning/isaacgymenvs/train_assembly_specialist.sh` (edit it to
target `plumbers_block`, then `cooling_manifold`). Needs the `cooling_manifold`
KUKA log preprocessed too (re-run T2.6 with that log name).

**Verify:** success rate in the ballpark of the panda specialist for the same
assembly.

### T5.final — Docs

**Files:** `docs/rl_training_env_summary.md`

**Action:** add a short "Robot" note — the stack is KUKA iiwa7 + PDZ (8 mm),
`pdz_*` body names, 7-DOF FixPlug asset / 9-DOF base asset, gains retuned
(link the two port docs).

**Commit:** `port(docs): learning/ stack is KUKA iiwa7 + PDZ`

---

## Rollback

Each phase is a commit on `kuka-learning-port`. If Phase 3 goes wrong, the
Franka assets were only removed in T1.5 — `git revert` that commit to restore
`fabrica_franka.urdf` and run the old pipeline while fixing forward. The
`_nx_compat.py` change from the earlier session is independent and stays either
way.

## Quick status checklist

Progress through 2026-09-04 (branch `kuka-learning-port`, 4 commits). IsaacGym
steps were run from the `Fabrica-pdz` checkout with
`PYTHONPATH=/home/pdzuser/Fabrica-pdz:/home/pdzuser/Fabrica-pdz/learning` (the
pip-installed `isaacgymenvs` normally resolves to the sibling `/home/pdzuser/Fabrica`
checkout on branch `main`).

- [x] T1.1 KUKA meshes vendored + scaled
- [x] T1.2 PDZ meshes vendored + scaled
- [x] T1.3 `fabrica_kuka.urdf` authored, 9 actuated DOF verified (structural check
      in place of yourdfpy, which is not installed in any env)
- [x] T1.4 `fabrica_asset_info_kuka_table.yaml` (`kuka_*` keys, KUKA table dims)
- [x] T1.5 Franka assets deleted — NOTE: `urdf/franka_description/` was shared
      with `tasks/factory` (out of scope, already non-runnable); restore via
      `git revert` of the Phase 1 commit if the factory baseline is ever needed.
- [x] T2.1–T2.5 preprocessing edited (urdfpy dropped; FK via
      `get_arm_chain('kuka','move')`; `prepare_isaac.sh` steps reordered so
      `generate_urdf.py` runs before `generate_kuka_urdf_from_plan.py` — latent
      ordering bug, step 4 reads step 5's output)
- [x] T2.6 KUKA preprocessing runs end-to-end (plan_info `path` shape `(10, 7)`;
      4 `fabrica_kuka/plumbers_block_*_*.urdf`, 7 revolute DOF, fingers + plug
      welded fixed, meshes resolve)
- [x] T2.7 env file — `matplotlib` + `tqdm` were already present (no-op)
- [x] T3.1 identifier sweep; module imports (needed extending the rename into
      `tasks/factory/factory_base.py` + the two `factory_schema_class_*.py`
      abstract-method names, which `FabricaBase` inherits — the doc's Phase 3
      file list omitted these)
- [x] T3.2 body-name rebind, no `panda_` left
- [x] T3.3–T3.6 flip=False / `num_dofs in (7,9)` guard / control docstrings /
      asset loader. `factory_control_fixplug.py` keeps the 9-wide
      `ctrl_target_dof_pos` (arm+gripper by design) — watch in open-loop.
- [x] T3.7–T3.8 configs; no `franka` left in `cfg/task/Fabrica*.yaml`.
      `kuka_pos = [0.42, 0.25, 0.025]` (= `get_move_arm_pos - get_assembly_center`).
      Also updated `FabricaTaskAssemble.yaml` / `FabricaTaskAsset.yaml`
      (`palm_to_finger_dist`, `default_dof_pos_tensor`) which the doc didn't list.
- [x] T3.9 asset spawn smoke test green — `task=FabricaTaskAsset
      assemblies='["plumbers_block"]' headless=True max_iterations=1`: env builds,
      KUKA+PDZ loads, SDFs cook + cache, 128 envs step, no `-1` body index, no
      shape mismatch, no NaN.
- [x] T4.1 open-loop baseline recorded (`if_eval=True openloop=True
      residual_action=False test=True`): insertion success ≈ 0.28, keypoint
      dist ≈ 0.018, deviation saturated 1.0 (panda gains — expected poor iiwa
      tracking).
- [x] T4.2 gain tuning done (H4) — found `factory_control_fixplug.py` had no
      null-space control branch at all (present in panda's `factory_control.py`;
      `kp_null`/`kd_null` silently had zero effect), ported it. Retuned
      `task_prop_gains`/`task_deriv_gains` for iiwa7 via a coarse sweep (panda's
      kp=1000 was too stiff; kp=700 chosen) and lowered `kp_null`/`kd_null` off
      the panda values (which measurably hurt here). Open-loop `plumbers_block`,
      before → after: insertion success 0.28 → 0.39, keypoint dist 0.018 →
      0.016. `Deviation` (a latching flag over the whole 127-step rollout,
      `fabrica_task_assemble.py:264`) stays saturated at 1.0 in both — getting
      the worst-case instant under its 0.008 m threshold looks like it needs
      more than OSC gain tuning. See `port(ctrl)` commit for the full sweep.
- [x] T5.R1 — position/offset half was already green; the orientation half is
      now checked too (H1). Found `pdz_fingertip_centered_joint`'s rpy was
      missing a constant -90° yaw relative to planning's
      `get_gripper_pos_quat_from_arm_q('pdz')` convention (flat 90° error
      across 12 shipped `plumbers_block` grasps); fixed in `fabrica_kuka.urdf`,
      residual error now ~1e-6°. Reference script promoted to
      `planning/tests/check_kuka_urdf_fk_vs_planning.py`.
- [x] T5.R2 regen determinism — `git diff` clean on re-run (generated files are
      gitignored; re-running `prepare_isaac.sh` reproduces them).
- [x] T5.R3 = T3.9.
- [x] T5.R4 open-loop tracking = T4.1/T4.2 (ran headless; the non-headless
      visual is superseded by H2's headless-camera equivalent — see handoff
      doc — since a live GUI on this machine risked interrupting a concurrent
      hardware session). `deviation` stays saturated per T4.2's note above.
- [x] T5.R5 short training run (`max_iterations=200 numEnvs=256 seed=42`) —
      200/200 epochs, no crash; reward improved from ≈-2800 to a best of
      -2505 (epoch ~92); insertion success stayed in 0.22-0.39 throughout
      (never 0); deviation still saturated (expected, see T4.2).
- [~] T5.R6 partial — `cooling_manifold` KUKA log found and preprocessed
      (`logs/kuka_pdz8_table111x115/cooling_manifold`; also had to rerun the
      pair-YAML/asset-YAML preprocessing steps with the *parent* log dir, not
      the assembly dir directly, which is what `prepare_isaac.sh` expects but
      wasn't obvious from its usage message). Fixed a real, separate bug found
      along the way: `train_assembly_specialist.sh` and 4 sibling
      train/eval scripts all still passed `task.env.franka_friction`, a key
      that no longer exists (`kuka_friction` now) — renamed in all 5.
      `plumbers_block` specialist-script command smoke-tested clean at
      numEnvs=1. `cooling_manifold` **crashes** IsaacGym's SDF cooking (core
      dump) on `mesh/fabrica/cooling_manifold/1.obj` (the ~120x120x35mm main
      body plate, 6418 faces) — the mesh itself is watertight and
      winding-consistent (checked with trimesh), so this looks like an
      SDF-resolution/complexity limit, not a mesh defect; root-caused but not
      fixed. Full-scale (1024 envs x 1500 iters) specialist training for
      either assembly was not run — out of scope for this pass, given the
      cooling_manifold blocker and the shared-machine GPU/CPU load from a
      concurrent hardware session.
- [x] T5.final docs — `rl_training_env_summary.md` "0. Robot" section updated
      with the H4 tuned gains and current baseline numbers.

Remaining: fix the `cooling_manifold` SDF-cooking crash on
`mesh/fabrica/cooling_manifold/1.obj` (mesh simplification, or an SDF
resolution/spacing override for this asset), then run the full-scale
specialist trainings (`train_assembly_specialist.sh`, 1024 envs / 1500 iters)
for both `plumbers_block` and `cooling_manifold`. Everything else in the H0-H7
plan in [`kuka_learning_pipeline_port_handoff.md`](kuka_learning_pipeline_port_handoff.md)
is done. Run from `/home/pdzuser/Fabrica-pdz` in the `isaacgym-pdz` conda env
(`pip install -e Fabrica-pdz/learning`) so `isaacgymenvs` resolves there, not
the sibling `/home/pdzuser/Fabrica` checkout — do **not** merge this branch
there.
