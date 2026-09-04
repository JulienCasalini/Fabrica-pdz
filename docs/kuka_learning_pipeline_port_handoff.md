# KUKA `learning/` port — handoff for the remaining work

Companion to
[`kuka_learning_pipeline_port_plan.md`](kuka_learning_pipeline_port_plan.md) and
[`kuka_learning_pipeline_port_implementation.md`](kuka_learning_pipeline_port_implementation.md).
Phases 1–3 are **done and committed** on branch `kuka-learning-port`; this file
is the ordered work list for what is left (Phase 4 controller tuning, Phase 5
training/validation, and the two partial checks).

---

## 0. Where things stand

Branch `kuka-learning-port`, 5 commits off `dual-arm-kuka`:

| commit | phase |
|---|---|
| `022417f` | 1 — KUKA/PDZ URDF + meshes, Franka assets removed |
| `7da7e92` | 2 — preprocessing (urdfpy dropped, `generate_kuka_urdf_from_plan.py`) |
| `7fe77cc` | 3 — task rename + PDZ body rebind + KUKA configs |
| `325598b`, `0ebb05c` | docs (robot section + checklist status) |

Green so far: T1.1–T1.5, T2.1–T2.7, T2.6 end‑to‑end, T3.1–T3.9 (R3),
T5.R2, and the geometric core of T5.R1 (URDF `pdz_hand` FK matches planning
flange FK to machine precision + fingertip offset 0.1485 m).

Recorded but not yet acted on — **T4.1 open-loop baseline** (panda gains,
`plumbers_block`): insertion success ≈ 0.28, keypoint dist ≈ 0.018, deviation
saturated at 1.0.

Left: **H1–H7 below.**

---

## Environment — run everything in `Fabrica-pdz`, in a dedicated conda env

There are **two checkouts of this repo** on the machine:

| path | branch | role |
|---|---|---|
| `/home/pdzuser/Fabrica-pdz` | `kuka-learning-port` | **the port — work here** |
| `/home/pdzuser/Fabrica` | `main` | unrelated; leave untouched |

The stock `isaacgym` conda env has `isaacgymenvs` **editable‑installed from
`/home/pdzuser/Fabrica/learning`**, so `import isaacgymenvs` there loads the
*other* checkout. The Phase 1–3 IsaacGym runs in this session were done from
`Fabrica-pdz` only by forcing `PYTHONPATH` — that is a stopgap, not the plan.

**Do H0 first:** stand up a custom conda env whose `isaacgymenvs` points at
`Fabrica-pdz`, and run every command below from `/home/pdzuser/Fabrica-pdz`
with that env active. Do **not** merge this branch into `/home/pdzuser/Fabrica`
and do **not** `pip install -e` the `Fabrica` tree again.

### H0 — isolated conda env for the `Fabrica-pdz` learning stack

**Action:**

```bash
# clone the working isaacgym env so the isaacgym / PyTorch / CUDA stack is intact
conda create -n isaacgym-pdz --clone isaacgym
conda activate isaacgym-pdz

# repoint the editable install at THIS checkout
pip uninstall -y isaacgymenvs
pip install -e /home/pdzuser/Fabrica-pdz/learning        # setup.py lives in learning/

# vendored helper that is .gitignored (learning/.gitignore: *wandb*) and missing
# from this checkout — copy it in once:
cp /home/pdzuser/Fabrica/learning/isaacgymenvs/utils/wandb_utils.py \
   /home/pdzuser/Fabrica-pdz/learning/isaacgymenvs/utils/wandb_utils.py
# (already copied in this session; re-copy after a clean checkout)
```

Preprocessing (Phase 2 / H6) still runs in **`fabrica-kuka-pdz8`** as before —
that env is unaffected.

**Verify:**

```bash
conda activate isaacgym-pdz
python -c "import isaacgymenvs, os; print(os.path.dirname(isaacgymenvs.__file__))"
# -> /home/pdzuser/Fabrica-pdz/learning/isaacgymenvs   (NOT /home/pdzuser/Fabrica/...)
cd /home/pdzuser/Fabrica-pdz/learning/isaacgymenvs
python train.py task=FabricaTaskAsset task.env.assemblies='["plumbers_block"]' \
  headless=True max_iterations=1
# -> runs to "MAX EPOCHS NUM!", SDFs cached, no traceback
```

If `import isaacgymenvs` still resolves to `/home/pdzuser/Fabrica`, check for a
stale `.pth`/`__editable__*` entry in
`$(python -c 'import site,sys; print(site.getsitepackages()[0])')` and remove it.

Everything from H1 on assumes: `conda activate isaacgym-pdz`, `cd
/home/pdzuser/Fabrica-pdz/learning/isaacgymenvs`, no `PYTHONPATH` override
needed.

---

## H1 — finish T5.R1 (URDF ↔ planning FK, orientation half)

**Why:** the position + fingertip‑offset half is green; the *orientation*
convention (`get_gripper_pos_quat_from_arm_q` applies a basis‑direction remap)
was not cross‑checked because `yourdfpy` is not installed anywhere. R1 is the
single highest‑value check — a wrong flange orientation trains the wrong pose
while every later rung still "passes".

**Files:** none (throwaway script).

**Action:** in **`fabrica-kuka-pdz8`** (has `planning`, `scipy`):

```bash
pip install yourdfpy            # or trimesh-only URDF FK
```

For 10+ shipped grasps from
`logs/kuka_pdz8_cm_isaac/plumbers_block/grasps.pkl` (`d['grasps'][k]['move']`,
`Grasp.arm_q` is `[pad, A1..A7, pad]`, `Grasp.open_ratio`):

- planning: `chain = get_arm_chain('kuka','move')`;
  `pos_p, quat_p = get_gripper_pos_quat_from_arm_q(chain, arm_q, 'pdz')`.
- URDF: load `learning/assets/fabrica/urdf/fabrica_kuka.urdf`, place
  `lbr_link_0` at `get_move_arm_pos('kuka')/100` m with euler `[0,0,-pi/2]`,
  set `lbr_A1..A7 = arm_q[1:8]`, fingers `= 0.032*open_ratio`; read the world
  transform of **`pdz_fingertip_centered`**.
- compare `pos_p/100` (m) vs the URDF fingertip translation, and `quat_p` vs the
  URDF fingertip rotation **up to sign**.

A reference script for the position/offset half is in this session's scratchpad
(`r1_fk_check.py`); extend it to the fingertip frame + quaternion.

**Verify / pass:** agree to **< 1 mm and < 1°**. If the rotation is off, adjust
`pdz_hand_joint` `<origin rpy>` and/or the `pdz_fingertip_centered` frame in
`fabrica_kuka.urdf`, re-run H1, then re-run H6's preprocessing (the injected
plug origin depends on it). **Do not start H4+ until H1 is green.**

---

## H2 — T3.9 non‑headless visual (mesh flip + base pose)

**Files:** possibly `fabrica_base.py` / `fabrica_fixplug_env.py`
(`kuka_options.flip_visual_attachments`), `FabricaBase.yaml` (`kuka_pos`).

**Action:**

```bash
python train.py task=FabricaTaskAsset task.env.assemblies='["plumbers_block"]' \
  max_iterations=1                      # no headless -> viewer
```

**Verify:**
- KUKA renders solid (not inside‑out). If inverted, set
  `kuka_options.flip_visual_attachments = True` again in both files.
- Arm stands on the table at a plausible spot, flange pointing down, plug welded
  in the gripper at the rest pose, no interpenetration with the table/socket.
  A wrong `kuka_pos` shows here and in H3 (`deviation`).

---

## H3 — T5.R4: open‑loop tracking, non‑headless + record baseline

**Action:**

```bash
python train.py task=FabricaFixPlugTaskAssemble \
  task.env.assemblies='["plumbers_block"]' \
  task.env.if_eval=True task.env.openloop=True task.env.residual_action=False \
  test=True headless=True
# then again without headless for the visual
```
(`residual_action=False` is required — the task asserts `not (residual_action
and openloop)`; the impl doc's T4.1 command omits it.)

**Verify:** the welded plug visibly follows the disassembly path; record
`Insertion Success` / `Keypoint Dist` / `Deviation` (headless baseline this
session: 0.28 / 0.018 / 1.0 — `Deviation` is saturated, i.e. panda gains track
the iiwa poorly, which is what H4 fixes). No controller wind‑up / NaN.

---

## H4 — T4.2: retune OSC gains for iiwa7  → commit `port(ctrl)`

**Files:** `learning/isaacgymenvs/cfg/task/FabricaFixPlugTaskAssemble.yaml`
`ctrl:` block (`task_space_nullspace`), and `kuka_options.armature` in
`fabrica_base.py` / `fabrica_fixplug_env.py` (currently `0.01`).

**Action:** iterate with the H3 open‑loop command:
- raise translational `task_prop_gains[:3]` and `kd_null` first; keep
  `task_deriv_gains ≈ 2·sqrt(task_prop_gains)`;
- if the wrist oscillates, raise `armature` toward `~0.1`;
- watch nullspace drift off `kuka_rest_dof_pos`;
- if the sim blows up, revisit `FabricaBase.yaml sim.physx`
  (`max_depenetration_velocity`, `num_position_iterations`).

**Verify / pass:** open‑loop `Insertion Success` on `plumbers_block` ≳ the panda
open‑loop baseline for the same assembly, and `Deviation` no longer saturated.
Log the before/after numbers.

**Commit:** `port(ctrl): retune task-space nullspace gains for iiwa7`

---

## H5 — T5.R5: short training run

**Action:**

```bash
python train.py task=FabricaFixPlugTaskAssemble \
  task.env.assemblies='["plumbers_block"]' \
  max_iterations=200 task.env.numEnvs=256 headless=True seed=42
```

**Verify:** episode reward trends up; `Insertion Success` > 0 by iter 200. If
reward is flat, suspect the reward frame (H1) or the base pose (H2), not the
policy.

---

## H6 — T5.R6: `cooling_manifold` + full specialists

**Blocker:** only `logs/kuka_pdz8_cm_isaac/plumbers_block/` exists. A
`cooling_manifold` KUKA plan (`grasps.pkl` + `precedence.pkl` + `tree_opt.pkl`,
`arm == 'kuka'`, `gripper` starts `pdz`) must exist under some `logs/<name>/`
first.

**Action:**

1. Preprocess that log — in **`fabrica-kuka-pdz8`**, from
   `/home/pdzuser/Fabrica-pdz`:
   ```bash
   conda activate fabrica-kuka-pdz8
   bash learning/preprocessing/prepare_isaac.sh <cooling_manifold_log_name>
   ```
   (produces `.../data/plan_info/cooling_manifold.pkl` and
   `learning/assets/fabrica/urdf/fabrica_kuka/cooling_manifold_*_*.urdf`).
2. Edit `learning/isaacgymenvs/train_assembly_specialist.sh` to target
   `plumbers_block`, then `cooling_manifold`; run it (in `isaacgym-pdz`).
3. Clean up the `--franka-dir` / "Franka" strings still in
   `train_assembly_*.sh` / `eval_*.sh` (comment/arg cleanup, plan doc §Appendix C).

**Verify:** success rate in the ballpark of the panda specialist for the same
assembly.

**Commit:** roll into the Phase 5 commit
`port(docs): learning/ stack is KUKA iiwa7 + PDZ` follow‑ups, or a dedicated
`port(train): KUKA specialists for plumbers_block + cooling_manifold`.

---

## H7 — finalise docs + checklist

**Files:** `docs/rl_training_env_summary.md`,
`docs/kuka_learning_pipeline_port_implementation.md` (checklist).

**Action:** in `rl_training_env_summary.md` §0 Robot, replace the "gains still
panda / Phase 4 pending" note and the panda‑gain baseline numbers with the H4
tuned numbers; tick the remaining checklist boxes.

---

## Watch‑items carried into H1–H6

- **`factory_control_fixplug.py:18`** — `ctrl_target_dof_pos = torch.zeros((num_envs, 9))`
  then only `[:, 0:7]` written. Left as‑is (matches upstream `factory_control.py`
  and the panda pipeline; it is arm+gripper‑wide by design, and the FixPlug
  asset's 2 welded finger DOF are absent so columns 7–8 are inert). If H3/H5
  shows the arm not tracking or a DOF‑target misalignment, this is the first
  suspect — drive it from `self.num_dofs` instead of the literal `9`.
- **`kuka_pos = [0.42, 0.25, 0.025]`** was derived as `get_move_arm_pos('kuka') −
  get_assembly_center('kuka')` (the shipped `franka_pos` was hand‑tuned and did
  *not* follow that formula). H2/H3 confirm it. If the plug sits off the socket
  at rest, this is why.
- **`kuka_gripper_width_max = 0.064`** (2 × `PDZ_JAW_TRAVEL`) is used as
  `width_max · open_ratio` per finger and relies on IsaacGym clamping to the
  0.032 joint limit — same over‑drive‑then‑clamp pattern as panda's 0.080.
- **`factory/` files were renamed** (`factory_base.py`,
  `factory_schema_class_{base,task}.py`) because `FabricaBase` inherits them;
  the factory baseline tasks are already non‑runnable (their
  `franka_description` meshes were dropped in Phase 1).

## Rollback

Each phase is one commit on `kuka-learning-port`. Phase 1 (`022417f`) is the
only destructive one (asset deletion) — `git revert 022417f` restores
`fabrica_franka.urdf` + `franka_description/` (also un‑breaks `tasks/factory`).
The generated `learning/assets/fabrica/urdf/fabrica_kuka/` and
`.../data/plan_info/*.pkl` are gitignored and reproduced by
`prepare_isaac.sh`.
