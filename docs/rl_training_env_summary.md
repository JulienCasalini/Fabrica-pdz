# Handoff: RL training environments (IsaacGym) — action/observation/reward

Reference for anyone picking up the `learning/` RL stack. Covers **what the
policy sees, what it outputs, and what it is rewarded for** in the IsaacGym
training environments, plus where each piece lives in code.

Scope: the `learning/isaacgymenvs/` tree only. This is a fork of NVIDIA
**IsaacGymEnvs / Factory**, itself adapted from
[AutoMate](https://bingjietang718.github.io/automate/) (see `learning/README.md`).
The planning / rendering / Gazebo pipeline in the repo root is unrelated except
that it produces the **disassembly paths** the reward depends on (see §6).

---

## TL;DR

| | `FabricaFixPlugTaskAssemble` (main, paper) | `FabricaTaskAssemble` | `FabricaTaskAsset` |
|---|---|---|---|
| RL? | yes | yes | no — asset loader only |
| Actions | **3** — EE position deltas (Δx,Δy,Δz), path-aligned, residual on a scripted approach | 3 — EE position deltas, world frame | 12 (unused) |
| Observations | **3** — `socket_pos_observed − plug_pos` (noised), path-aligned | 3 — same | 32 (unused) |
| States (critic) | **6** — observed delta + noise-free delta | 6 — same | — |
| Reward | `1e3 · −clamp(‖plug − socket_real‖, max=0.03)` | `1e-4 · −clamp(…)` | none |
| Control | `task_space_nullspace` impedance, 30 Hz | `task_space_impedance`, 60 Hz | — |
| Episode | 128 steps, timeout-only reset | 128 steps, timeout-only reset | — |
| Algo | PPO (rl_games `a2c_continuous`), asymmetric AC | same | — |

- Orientation and gripper are **not** actioned — position-only policy.
- Reward has a **single term** (distance to socket). No success bonus, no action
  or contact penalty. Success / path-deviation are *logged only*.
- The reward needs a precomputed disassembly path per assembly
  (`tasks/fabrica/data/plan_info/<assembly>.pkl`). No path ⇒ cannot train.

---

## 0. Robot

The `learning/` stack is **KUKA LBR iiwa7 + PDZ** parallel-jaw gripper (8 mm pads,
bare `pdz`). Franka/Panda has been removed entirely — no `arm_type` switch, no
compatibility path. Ported 2026-09 on branch `kuka-learning-port`; see
[`kuka_learning_pipeline_port_plan.md`](kuka_learning_pipeline_port_plan.md) and
[`kuka_learning_pipeline_port_implementation.md`](kuka_learning_pipeline_port_implementation.md).

- Bodies bound by name: `lbr_link_0..7`, `pdz_hand`, `pdz_left_finger`,
  `pdz_right_finger`, `pdz_fingertip_centered` (OSC target + reward frame,
  0.1485 m out along +z from `pdz_hand` = `get_pdz_grasp_base_offset()`).
- DOF layout unchanged from panda: 7 revolute (`lbr_A1..A7`) then 2 prismatic
  fingers → `arm_dof_pos = dof_pos[:, 0:7]`, `gripper_dof_pos = dof_pos[:, 7:9]`.
  Base asset `fabrica_kuka.urdf` is 9-DOF (movable fingers); the generated
  `fabrica_kuka/<assembly>_<plug>_<socket>.urdf` for the paper task welds the
  fingers → **7 actuated DOF**.
- Assets: `learning/assets/fabrica/urdf/fabrica_kuka.urdf`,
  `learning/assets/urdf/{kuka,pdz}_description/meshes/` (pre-scaled cm→m),
  `learning/assets/fabrica/yaml/fabrica_asset_info_kuka_table.yaml`.
- Base pose from `planning`: `kuka_pos = get_move_arm_pos('kuka') -
  get_assembly_center('kuka') = [0.42, 0.25, 0.025]`, `kuka_euler = [0, 0, -π/2]`,
  `kuka_rest_dof_pos = get_kuka_arm_chain().rest_q`.
- OSC / impedance gains in `FabricaFixPlugTaskAssemble.yaml` were retuned for
  iiwa7 in Phase 4 (H4, [`kuka_learning_pipeline_port_handoff.md`](kuka_learning_pipeline_port_handoff.md)):
  translational `task_prop_gains`/`task_deriv_gains` lowered from the panda
  values (kp=1000, too stiff for iiwa7 — raising it further only got worse) to
  kp=700, and `kp_null`/`kd_null` lowered from the panda values (which measurably
  hurt open-loop tracking here) to a gentle regularizer. That same H4 pass also
  found and fixed a real gap: `factory_control_fixplug.py` had no null-space
  control branch at all (present in the panda `factory_control.py`), so
  `kp_null`/`kd_null` previously had zero effect on the KUKA controller.
  Open-loop baseline on `plumbers_block`, before → after H4 (4-batch eval avg):
  insertion success 0.28 → 0.39, keypoint dist 0.018 → 0.016. `Deviation` is a
  latching flag that trips once tracking error ever exceeds 0.008 m anywhere in
  the 127-step rollout (`fabrica_task_assemble.py:264`) — it stays saturated at
  1.0 in both cases; getting the worst-case instant under that bar looks like it
  needs more than OSC gain tuning (see H4's commit for the full gain sweep).

---

## 1. File map

| Concern | File |
|---|---|
| Task list / registration | `learning/isaacgymenvs/tasks/__init__.py` |
| Asset-only env | `tasks/fabrica/fabrica_task_asset.py` + `cfg/task/FabricaTaskAsset.yaml` |
| Assemble task (obs + reward live here) | `tasks/fabrica/fabrica_task_assemble.py` + `cfg/task/FabricaTaskAssemble.yaml` |
| Fixed-plug assemble task (paper) | `tasks/fabrica/fabrica_fixplug_task_assemble.py` + `cfg/task/FabricaFixPlugTaskAssemble.yaml` |
| Env base (scene, tensors, `step`) | `tasks/fabrica/fabrica_env.py`, `tasks/fabrica/fabrica_fixplug_env.py` |
| Shared base cfg | `cfg/task/FabricaBase.yaml`, `cfg/task/FabricaEnv.yaml`, `cfg/task/FactoryBase.yaml` |
| Path-transform / residual helpers | `tasks/fabrica/fabrica_algo_utils.py` |
| Low-level controller | `tasks/fabrica/factory_control_fixplug.py`, `tasks/factory/factory_control.py` |
| PPO configs | `cfg/train/Fabrica{FixPlug,}TaskAssemblePPO.yaml`, `cfg/train/FabricaTaskAssetPPO.yaml` |
| Generic VecTask (`clip_obs`, `clip_actions`, spaces) | `tasks/base/vec_task.py` |

**Inheritance:** `FabricaFixPlugTaskAssemble(FabricaFixPlugEnv, FabricaTaskAssemble)`
— it reuses `FabricaTaskAssemble.compute_observations` / `_update_rew_buf` /
`_update_reset_buf` verbatim and only overrides `pre_physics_step`,
`post_physics_step`, `reset_idx`, `_reset_kuka`, `_reset_object`,
`_apply_actions_as_ctrl_targets`, `step`. The env/base files contain **no** reward
or observation logic (`grep` for `rew_buf` there returns nothing).

---

## 2. `FabricaTaskAsset` — no RL

`python train.py task=FabricaTaskAsset` just spawns the KUKA + parts and holds
them at rest. `numObservations: 32`, `numActions: 12` in the YAML are inherited
placeholders; `compute_observations`, `_update_rew_buf`, `_update_reset_buf`,
`pre_physics_step` are all empty (`fabrica_task_asset.py:104-121`). Use it to
sanity-check asset loading / SDF generation, not for training.

Everything below is about the two **Assemble** tasks.

---

## 3. Action space

`numActions: 3`. Continuous. The policy is an unbounded diagonal Gaussian
(`cfg/train/*PPO.yaml`: `continuous_a2c_logstd`, `fixed_sigma: True`), so nominal
range is `[-1, 1]` but there is **no hard clip** — `clipActions` is unset in every
Fabrica YAML, so `clip_actions = np.Inf` (`vec_task.py:116`, `:374`). Domain
randomization can add action noise if `dr_randomizations['actions']` is set
(off by default).

### 3.1 Meaning

Interpreted as **fingertip-centered end-effector position displacements**
(`_apply_actions_as_ctrl_targets`):

```
ctrl_target_fingertip_centered_pos  = fingertip_centered_pos + pos_actions
ctrl_target_fingertip_centered_quat = <held fixed>          # no rotation action
```

- `FabricaTaskAssemble._apply_actions_as_ctrl_targets` — `fabrica_task_assemble.py:463`
  — target quat = current `fingertip_centered_quat`; gripper target passed as
  `0.0` but the plug is kept attached each step (`_attach_plug_to_gripper`,
  `ATTACH_PLUG_TO_GRIPPER = True`).
- `FabricaFixPlugTaskAssemble._apply_actions_as_ctrl_targets` —
  `fabrica_fixplug_task_assemble.py:89` — target quat = the pose latched at reset
  (`ctrl_target_fingertip_centered_quat_true`); plug is rigidly welded to the
  gripper by the env, so there is no gripper action at all.

Then `generate_ctrl_signals()` runs the low-level controller.

### 3.2 Scaling (`do_scale=True`)

```python
pos_actions = actions[:, 0:3] @ diag(cfg_task.rl.pos_action_scale)
```

| | `pos_action_scale` (m per unit action) |
|---|---|
| `FabricaFixPlugTaskAssemble` | `[0.005, 0.005, 0.005]` |
| `FabricaTaskAssemble` | `[0.002, 0.002, 0.002]` |

`force_action_scale` / `torque_action_scale` exist in YAML but are unused (no
force/torque action channel).

### 3.3 Path transform (`_preprocess_actions`, `fabrica_task_assemble.py:427`)

Enabled by `task.env.path_transform` (**True** for FixPlug; the key is absent
from `FabricaTaskAssemble.yaml`). When on, the raw action is treated as being in
a frame **aligned with the disassembly path** (z = along the path from assembled
→ pre-assembled). The env:

1. multiplies `actions[:, 2]` by `path_scale`
   (`= ‖path[0] − path[-1]‖ / 0.02`, a per-env constant), then
2. `undo_deltapos_path_transform(...)` rotates it back to world coordinates.

So the policy reasons in a canonical "insert = −z" frame regardless of the real
insertion direction.

### 3.4 Residual action (`_preprocess_actions`)

Controlled by `task.env.residual_action` / `task.env.openloop` (mutually
exclusive; FixPlug has `residual_action: True`, `openloop: False`).

```
residual = normalize(disassembly_path[:, 0, :3] − plug_pos)   # unit vector toward path start (pre-assembled)
residual_action:  actions = policy_out + residual
openloop:         actions = residual                          # scripted, ignores policy
```

Net effect for the paper task: the policy learns a **correction on top of a
scripted straight-line approach toward the start of the disassembly path**, in
the path-aligned frame. There are further commented-out variants in that method
(random baseline, open-loop takeover near success) — not active.

### 3.5 Low-level controller

`ctrl.ctrl_type` in the task YAML:

| Task | `ctrl_type` | `controlFrequencyInv` |
|---|---|---|
| `FabricaFixPlugTaskAssemble` | `task_space_nullspace` | `2` → 30 Hz |
| `FabricaTaskAssemble` | `task_space_impedance` | `1` → 60 Hz |

Sim runs at 60 Hz (`FabricaBase.yaml`: `sim.dt: 0.016667`, `substeps: 2`).
Gains (`task_prop_gains` / `task_deriv_gains`, and `kp_null`/`kd_null` for the
nullspace variant) are in the `ctrl:` block of each task YAML.

---

## 4. Observation space

`numObservations` / `numStates` set in the task YAML; both Assemble tasks use
**`numObservations: 3`, `numStates: 6`** (larger commented-out alternatives are
in `FabricaFixPlugTaskAssemble.yaml:15-18`). This is an **asymmetric
actor-critic** setup: `obs_buf` → policy, `states_buf` → central value function
(`num_states > 0` path in `vec_task.py`, `central_value_config` in the PPO YAML).

Built every step in `FabricaTaskAssemble.compute_observations`
(`fabrica_task_assemble.py:187`):

```
delta_pos_observed = socket_pos_observed − plug_pos      # what the policy gets
delta_pos_real     = socket_pos_real     − plug_pos      # noise-free, critic only
```

If `path_transform`: both deltas are run through `do_deltapos_path_transform`
and their z-component is divided by `path_scale` (so the "insertion axis"
observation is normalized to the path length).

| Buffer | Contents | Dim |
|---|---|---|
| `obs_buf` (policy) | `delta_pos_observed` | 3 |
| `states_buf` (critic) | `delta_pos_observed` ∥ `delta_pos_real` | 3 + 3 = 6 |

Commented-out extras already wired for experimentation: `delta_quat`,
`last_delta_pos_observed`, `last_delta_quat`, and an EMA
`prev_delta_pos_observed = 0.2·last + 0.8·prev` (`:196`). Re-enabling any of them
means bumping `numObservations` / `numStates` to match.

### 4.1 Observation noise

The **observed** socket position is corrupted; the critic sees the truth.
In `_reset_socket` (`fabrica_task_assemble.py:334`):

```
socket_pos_noise ~ U(-1, 1) ⊙ cfg_task.randomize.socket_pos_noise      # per reset, fixed for the episode
socket_pos_real  = socket_pos_observed + socket_pos_noise
```

| Task | `randomize.socket_pos_noise` (m) |
|---|---|
| `FabricaFixPlugTaskAssemble` | `[0.003, 0.003, 0.003]` |
| `FabricaTaskAssemble` | `[0.002, 0.002, 0.000]` |

`fingertip_centered_pos_noise` / `_rot_noise` / `socket_rot_noise` are all zero.

### 4.2 Clipping

`clipObservations` is unset in every Fabrica YAML ⇒ `clip_obs = np.Inf`
(`vec_task.py:115`), so obs/states are effectively unclipped at the env boundary.
`normalize_input: True` in the PPO config means rl_games running-mean-std
normalizes them inside the network instead.

---

## 5. Reward

**One function, one term.** `FabricaTaskAssemble._update_rew_buf`
(`fabrica_task_assemble.py:236`), used unchanged by the FixPlug task.

```python
keypoint_delta_pos = plug_pos − socket_pos_real
if path_transform:
    keypoint_delta_pos = do_deltapos_path_transform(keypoint_delta_pos, path[-1,:3], path[0,:3])
    keypoint_delta_pos[:, 2] /= path_scale
keypoint_dist = ‖keypoint_delta_pos‖

keypoint_rwd  = −clamp(keypoint_dist, max=0.03)          # "neg-linear" (ACTIVE)
rew_buf       = cfg_task.rl.keypoint_reward_scale * keypoint_rwd
```

So: **negative distance from the held plug to the true socket pose**, measured in
the path-aligned frame, linearly clamped at 3 cm, then scaled.

| Task | `rl.keypoint_reward_scale` |
|---|---|
| `FabricaFixPlugTaskAssemble` | `1e3` |
| `FabricaTaskAssemble` | `1e-4` |

Reward-shape alternatives are present but commented out (`:248-251`):

| Name | Expression |
|---|---|
| rev-linear | `1 / clamp(dist, min=5e-4)` |
| neg-linear *(active)* | `−clamp(dist, max=0.03)` |
| neg-quad | `−clamp(dist, max=0.03) ** 2` |
| neg-log | `−log(clamp(dist, min=5e-4))` |

Despite `num_keypoints: 4` / `keypoint_scale` in the YAML and the "keypoint"
naming (inherited from Factory/AutoMate, which sum distances over several body
keypoints), the current code uses a **single point** — the plug origin vs. the
socket origin. The keypoint params are dead config.

### 5.1 What is NOT in the reward

- No success/insertion bonus.
- No action-magnitude, jerk, contact-force, or energy penalty.
- No orientation-error term.
- No imitation / SAPU / SDF-penetration terms (AutoMate had these; not ported).

### 5.2 Metrics logged but not rewarded

Latched booleans, reset per episode, averaged into `extras` on the last step
(`:266-271`, printed to stdout):

| Key | Condition |
|---|---|
| `insertion_successes` | `keypoint_dist < rl.close_error_thresh` (`0.005 m`) at any step |
| `deviation` | min distance from `plug_pos` to any disassembly-path point `> rl.deviation_thresh` (`0.008 m`) at any step |
| `keypoint_reward` | mean of `keypoint_reward_scale · keypoint_rwd` |

These drive evaluation reporting only; they do **not** affect `rew_buf` or resets.
A curriculum on socket-reset difficulty keyed off `insertion_successes`
(`get_curriculum_difficulty`) is implemented in `_reset_socket` but **commented
out** (`:344-356`).

---

## 6. Episode & reset

- **Length:** `rl.max_episode_length = 128` steps (both Assemble tasks;
  `FabricaTaskAsset` uses 1024).
- **Reset trigger:** timeout only. `_update_reset_buf` (`:273`) sets
  `reset_buf = 1` where `progress_buf >= max_episode_length − 1`. **No** early
  termination on success or on path deviation.
- `timeout_buf` is set alongside and fed to the PPO config's
  `value_bootstrap: True`.
- **On reset** (`reset_idx`): KUKA arm DOFs → `arm_dof_pos_preassembly` (from the
  plan pkl); socket re-randomized; for FixPlug the plug rides with the gripper;
  for `FabricaTaskAssemble` the plug is placed at `disassembly_path[-1]` and
  re-attached (or grasped, if `ATTACH_PLUG_TO_GRIPPER` were False).

---

## 7. The disassembly-path dependency (important)

Both the **residual action** (§3.4), the **path transform** (§3.3), the
**reward** (§5), and the **deviation metric** (§5.2) consume a per-env
disassembly trajectory:

- Loaded in `FabricaTaskAssemble._load_assembly_plan_info`
  (`fabrica_task_assemble.py:90`) from
  `tasks/fabrica/data/<data_dir>/<plan_info_dir>/<assembly>.pkl`
  → `tasks/fabrica/data/plan_info/<assembly>.pkl` by default.
- Each pkl is `{(part_plug, part_socket): {'arm_q_plug': [q_pre, q_assembled],
  'arm_q_socket', 'open_ratio_plug', 'open_ratio_socket', 'path'}}`.
- `path` is `(T, 7)` — pos(3)+quat(4) — recentred to
  `assembly_center + table_height` at load. `path[0]` = pre-assembled (start of
  disassembly), `path[-1]` = assembled.
- `path_scale = ‖path[0,:3] − path[-1,:3]‖ / 0.02` per env.

**You must generate these paths (via the disassembly planner) before training a
policy for an assembly.** Missing pair ⇒ `ValueError` at init (`:118`).
Default assembly set: `cfg/task/FabricaEnv.yaml` → `beam, car, cooling_manifold,
duct, gamepad, plumbers_block, stool_circular`. Preprocessing entry points live
in `learning/preprocessing/` (`prepare_isaac*.py`, `prepare_isaac.sh`).

---

## 8. PPO / learning config

`cfg/train/FabricaFixPlugTaskAssemblePPO.yaml` (TaskAssemble variant is
near-identical):

| Field | Value |
|---|---|
| algo / model | `a2c_continuous` / `continuous_a2c_logstd` (rl_games) |
| network | MLP `[256, 128, 64]`, `elu`, `separate: False`, `fixed_sigma` |
| asymmetric critic | `central_value_config` present → consumes `states_buf` (6-d) |
| normalize | `normalize_input: True`, `normalize_value: True`, `value_bootstrap: True` |
| γ / τ | `0.99` / `0.95` |
| lr | `1e-4`, `lr_schedule: fixed` |
| `num_actors` | `= task.env.numEnvs` (256 for both Assemble tasks; 128 for Asset) |
| mixed precision / multi-GPU | `mixed_precision: True`, `multi_gpu` from CLI |

An LSTM block is present but commented out in the network config.

---

## 9. How to run

From `learning/isaacgymenvs/isaacgymenvs` (per `learning/README.md`):

```bash
# load assemblies only, no training
python train.py task=FabricaTaskAsset
python train.py task=FabricaTaskAsset task.env.assemblies=["beam"]

# train the paper task for one assembly
python train.py task=FabricaFixPlugTaskAssemble task.env.assemblies=["beam"]

# common overrides
#   headless=True                       no viewer
#   task.env.numEnvs=1024               parallel envs
#   seed=-1 | seed=42                   RNG
#   max_iterations=1000                 training length
#   checkpoint=<path>                   resume
#   checkpoint=<path> test=True task.env.if_eval=True     evaluate a policy
```

First run generates SDFs for the assets (slow, then cached).
Eval helper scripts: `eval_assembly_{specialist,generalist}.sh`,
`eval_openloop.sh`; train helpers: `train_assembly_{specialist,generalist}.sh`.

---

## 10. Gotchas / open threads

- **Action is position-only.** Orientation is frozen at the reset pose. If a plan
  needs reorientation during insertion, this env cannot express it.
- **`FabricaTaskAssemble.yaml` omits `path_transform` / `residual_action` /
  `openloop`.** `_preprocess_actions` reads `self.cfg_task.env.path_transform`
  directly — running that task will `KeyError`/`ConfigAttributeError` unless the
  key is added. The FixPlug task is the maintained one.
- **`clip_actions` / `clip_obs` are `Inf`.** The `# values = [-1, 1]` comments
  describe intent, not an enforced bound.
- **"keypoint" is a misnomer here** — single point, not 4. `num_keypoints` /
  `keypoint_scale` are unused.
- **Reward scale differs by 7 orders of magnitude** between the two Assemble
  tasks (`1e3` vs `1e-4`) — do not copy one into the other without rechecking.
- **Curriculum + path-guided socket reset are written but disabled** in
  `_reset_socket`. Re-enabling is the obvious next experiment lever.
- **No success termination** means every episode runs the full 128 steps; success
  rate is a post-hoc metric, not a training signal beyond the distance shaping.
- Sim contact quality is tuned in `FabricaBase.yaml` `sim.physx`
  (`num_position_iterations: 16`, `contact_offset: 0.005`, etc.) — relevant if
  insertion clearances are tight.

---

## 11. Where to look next

| Question | Start at |
|---|---|
| How the target pose becomes joint torques | `factory_control_fixplug.py` / `tasks/factory/factory_control.py` (`generate_ctrl_signals`) |
| Scene / actor setup, tensor acquisition | `fabrica_fixplug_env.py`, `fabrica_env.py`, `factory_base.py` |
| Path-frame math | `fabrica_algo_utils.py` (`do_/undo_deltapos_path_transform`, `closest_point_on_path`, `sample_random_points_on_trajectory`) |
| Generating the plan pkls | `learning/preprocessing/prepare_isaac*.py` |
| Adding obs/reward terms | `fabrica_task_assemble.py:187` (obs), `:236` (reward) + bump `numObservations`/`numStates` in the task YAML |
