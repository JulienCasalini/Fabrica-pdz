# KUKA `learning/` port — handoff #2: findings from working H0–H7

Companion to
[`kuka_learning_pipeline_port_handoff.md`](kuka_learning_pipeline_port_handoff.md)
(the H0–H7 work list this session executed),
[`kuka_learning_pipeline_port_implementation.md`](kuka_learning_pipeline_port_implementation.md)
(checklist, now updated) and
[`rl_training_env_summary.md`](rl_training_env_summary.md) (env reference, now
updated). This file is the **findings + conclusions** from that pass, and the
ordered list of what's actually left.

Branch `kuka-learning-port`, 4 new commits on top of the H0–H7 handoff:

| commit | what |
|---|---|
| `811cdf5` | H1 fix — `pdz_fingertip_centered` orientation |
| `17a845b` | H4 fix + tune — null-space control + iiwa7 OSC gains |
| `f4b222b` | H6 fix — stale `franka_friction` key in 5 scripts |
| `367c0cb` | H7 — docs |

All of H0–H5 and most of H6/H7 are done. Two things are still open, both
described in detail below: the `cooling_manifold` SDF-cooking crash, and the
`Deviation` metric ceiling. Everything else in the original handoff's H0–H7
list is closed out.

---

## Finding 1 — `pdz_fingertip_centered` was rotated wrong (H1)

**Symptom:** T5.R1's orientation half (never checked before this pass) showed
a **flat 90° error**, identical across all 12 shipped `plumbers_block` grasps
regardless of arm pose — the signature of a constant frame-convention bug, not
a per-grasp IK/dynamics issue.

**Root cause:** `pdz_fingertip_centered_joint` in `fabrica_kuka.urdf` had
`rpy="0 0 0"` relative to `pdz_hand`. Planning's
`get_gripper_pos_quat_from_arm_q('pdz')` remaps the raw flange rotation into a
"gripper convention" frame (approach = −Z, opening axis = +X, from
`get_pdz_basis_directions()`) — a fixed offset baked in independent of the
specific mesh mounting. The URDF's fingertip frame didn't carry that same
offset.

**Fix:** rotate `pdz_fingertip_centered_joint`'s origin by exactly `Rz(-90°)`
(rpy `0 0 -1.5707963267948966`), leaving `xyz="0 0 0.1485"` untouched (it's a
pure kinematics dummy frame, not tied to the visual/collision mesh — this
does not move the physical mesh or the fingertip point in space, only relabels
which local axis is "approach" vs "opening"). Verified by direct computation:
the correction is *exactly* `Rz(-90°)` to 1e-15 across all 12 grasps (i.e. it
really is a constant convention mismatch, not noise), and residual orientation
error after the fix is ~1e-6°.

**Why it matters beyond the FK check:** `pdz_fingertip_centered` is the frame
that "drives the fingertip_centered_* tensors, the OSC target and the reward
frame" (per the URDF's own header comment). A wrong orientation here would
have trained the policy against the wrong target orientation for every future
run — this is exactly the kind of bug the handoff doc called "the single
highest-value check."

**Reference script:** `planning/tests/check_kuka_urdf_fk_vs_planning.py`
(promoted from a throwaway diagnostic — run it after touching
`fabrica_kuka.urdf` or the KUKA/PDZ chain in `planning/robot/`).

---

## Finding 2 — the KUKA controller was missing null-space control entirely (H4)

**Symptom:** `kp_null` / `kd_null` overrides on the CLI had **zero** effect on
open-loop tracking metrics, at any value (0, 0.05, 1.0, 4.0 — bit-for-bit
identical output).

**Root cause:** `tasks/factory/factory_control.py` (panda) has a full
`do_null_space_ctrl` branch that adds a null-space torque term biasing the
redundant 7th DOF toward `default_dof_pos_tensor`, transparent to the
task-space motion. `tasks/fabrica/factory_control_fixplug.py` (the ported
KUKA/PDZ controller) had **no equivalent branch at all** — it went straight
from computing `task_wrench` to `J^T @ task_wrench` and stopped.  `kp_null`
and `kd_null` *were* being correctly parsed into `cfg_ctrl` (inherited via
`FabricaBase <- FactoryBase`), so nothing looked obviously broken from the
config side — the values were just never consumed.

**Fix:** ported the pseudo-inverse (non-inertial-comp) null-space branch from
`factory_control.py` into `factory_control_fixplug.py`, reading the existing
`kp_null`/`kd_null`/`default_dof_pos_tensor` config. Threaded `arm_dof_pos`
through as a new (optional, default `None`) parameter so the one real caller
(`fabrica_fixplug_base.py::_set_dof_torque`) could supply it.

**Sanity check:** with `kp_null=kd_null=0` the new branch is a byte-for-byte
no-op (confirmed by comparing runs with and without the code — identical
reward to 5 decimal places), so the branch itself introduces no behavior
change unless the gains are nonzero.

---

## Finding 3 — panda's OSC gains are measurably wrong for iiwa7, in both directions

**The gain sweep** (open-loop eval, `plumbers_block`, 4-batch average; kp =
`task_prop_gains[:3]`, kd always `2·sqrt(kp)` unless noted):

| kp (trans.) | armature | null-space | Insertion Success | Keypoint Dist |
|---|---|---|---|---|
| 1000 (panda, orig.) | 0.01 | off | 0.29 | 0.018 |
| 500 | 0.01 | off | 0.38 | 0.0155 |
| **700 (chosen)** | 0.01 | off | **0.39** | **0.0163** |
| 1500 | 0.01 | off | 0.16 | 0.042 |
| 2000 | 0.01 | off | 0.27 | 0.0184 |
| 4000, rotation kd at full critical damping | 0.01 | kp_null=4,kd_null=4 | 0.03 | 0.19 |
| 1000 | **0.1** | off | 0.28 | 0.018 |
| 2000 | **0.1** | off | 0.27 | 0.018 |
| 700 | **0.1** | off | 0.28 | 0.018 |
| 700 | 0.01 | panda values (kp_null=1, kd_null=2) | 0.23 | 0.023 |
| 700 | 0.01 | gentle (kp_null=0.05, kd_null=0.3, **chosen**) | 0.39 | 0.0163 |

Three things fell out of this that are worth remembering, because they
contradict what the original handoff doc guessed:

1. **Raising kp made tracking worse, not better**, once past ~700–1000. The
   handoff doc's H4 guidance ("raise translational `task_prop_gains[:3]`
   first") was a reasonable a priori guess but empirically backwards here —
   panda's kp=1000 was already too stiff for iiwa7's dynamics at the current
   armature, and pushing higher (1500–4000) degrades sharply.
2. **Raising `armature` (as the doc suggested "if the wrist oscillates") did
   not help.** It stabilizes higher kp (no more catastrophic blowup like the
   kp=4000 row), but the best it does is recover the *original* kp=1000
   baseline — never beats the lower-kp result. Net: armature=0.1 + any kp
   tested here is worse than armature=0.01 + kp=700. Left at `0.01`.
3. **Panda's null-space gains actively hurt.** `kp_null=1.0, kd_null=2.0` at
   kp=700 dropped Insertion Success from 0.39 to 0.23 — worse than having no
   null-space regularization at all. This is plausibly because
   `fabrica_task_assemble.py:68` overwrites `default_dof_pos_tensor` with the
   *assembled* pose (not `kuka_rest_dof_pos`), so during an open-loop
   **disassembly** replay the null-space term is pulling the redundant joint
   back toward assembly the whole time — a real tension between null-space
   regularization and a disassembly trajectory that current code doesn't
   resolve. Landed on a gentle regularizer (`kp_null=0.05, kd_null=0.3`) that
   measures as a no-op on this short eval but should still bound drift over
   the much longer RL rollouts in H5/H6.

**Bottom line:** `task_prop_gains=[700,700,700,50,50,50]`,
`task_deriv_gains=[52.9,52.9,52.9,1.41,1.41,1.41]`, `kp_null=0.05`,
`kd_null=0.3`, `armature=0.01` (unchanged). Insertion Success 0.28→0.39,
Keypoint Dist 0.018→0.016.

---

## Finding 4 — why `Deviation` stays saturated, and why that's not a failure of H4

`Deviation` is computed as (`fabrica_task_assemble.py:264`):

```python
self.deviations = torch.logical_or(self.deviations, deviation_dist > self.cfg_task.rl.deviation_thresh)
```

`deviation_thresh = 0.008` (8 mm). This is a **latching** flag: `logical_or`
accumulates across the whole 127-step rollout and never resets mid-episode.
Once tracking error exceeds 8 mm at *any single step*, that episode is
permanently flagged, even if it recovers immediately after. `Deviation: 1.0`
means "every episode in the eval batch had at least one such instant" — not
"the robot never tracks."

Our tuned Keypoint Dist (~16 mm) is the *average* error across the rollout,
already roughly 2× the 8 mm threshold. So the flag isn't tripping on a rare
spike — the typical error is already well above the line, meaning nothing
short of roughly halving the worst-case error (not just the average) would
move this metric. The gain sweep above shows that path is not open through
proportional/derivative tuning alone: pushing gains stiffer to shrink the
error made tracking *less* accurate (oscillation/overshoot), which is the
classic ceiling of pure PD feedback tracking a moving target — the controller
only reacts to error that has already appeared, so faster reference motion or
stiffer gains both trade lag for overshoot rather than eliminating either.

Two ways to actually move this metric, neither of which is "more OSC gain
tuning":

- **Feedforward control** — feed the controller the trajectory's target
  velocity/acceleration ahead of time (inverse-dynamics-style), rather than
  only reacting to position error after the fact. Would need work in
  `factory_control_fixplug.py::compute_dof_torque`.
- **Accept it and let residual RL close the gap** — this open-loop check was
  always meant as a sanity bar on the base controller, not a thing that has
  to be perfect standalone. The whole point of the residual-action
  formulation (H5/H6 training) is that the policy learns a correction on top
  of exactly this kind of imperfect open-loop tracking. H5's actual training
  run (200 iters) already shows Insertion Success staying well above 0 and
  reward improving despite Deviation being saturated the entire time — i.e.
  training does not appear to be blocked by this metric in practice.

**Recommendation:** don't chase `Deviation` further via `ctrl:` gains. If it
matters for a specific downstream use, it's a feedforward-control task, not a
tuning task.

---

## Finding 5 — `cooling_manifold`: preprocessing needed the *parent* log dir, and SDF cooking crashes on one mesh

**Preprocessing gotcha (fixed):** `prepare_isaac.sh <name>` / the individual
`prepare_isaac_*.py` scripts expect `--log-dir` to point at the **experiment
parent directory** (e.g. `logs/kuka_pdz8_table111x115`), which is then
scanned for assembly subdirectories — not at the assembly directory itself
(`logs/kuka_pdz8_table111x115/cooling_manifold`). Pointing at the assembly
directly makes step 2/3 silently produce nothing for that assembly (a
`fixture/precedence.pkl not found` message that looks like a warning but
means the whole assembly was skipped) while the rest of `prepare_isaac.sh`
reports "All preprocessing steps completed." **Symptom to watch for:** a
preprocessing run reports success but
`learning/isaacgymenvs/tasks/fabrica/data/plan_info/<assembly>.pkl` doesn't
exist afterward.

The `cooling_manifold` KUKA/PDZ plan used here:
`logs/kuka_pdz8_table111x115/cooling_manifold` (`arm=kuka`, `gripper=pdz`,
verified). A second candidate,
`logs/kuka_pdz8_cm_aruco/cooling_manifold_aruco_2`, also qualifies if this one
turns out to be the wrong source data.

**Blocker (not fixed):** with preprocessing corrected,
`learning/isaacgymenvs/tasks/fabrica/data/plan_info/cooling_manifold.pkl` and
the per-assembly URDFs (`fabrica_kuka/cooling_manifold_*_*.urdf`) generate
fine, but loading the task in IsaacGym **crashes with a core dump** during SDF
cooking:

```
~!~!~! Loaded/Cooked SDF triangle mesh 5 @ ...
[Error] [carb.gym.plugin] Failed to create SDF triangle mesh
<core dump>
```

Root-caused to `learning/assets/fabrica/mesh/fabrica/cooling_manifold/1.obj`
— the main body plate, ~120×120×35 mm, 6418 faces (the other 6 part meshes,
all much smaller, load fine). Checked with `trimesh`: **watertight and
winding-consistent** — this is not a broken/non-manifold mesh. It's the
biggest and most geometrically complex of the seven part meshes at the same
target SDF resolution (512) the smaller parts use, so this looks like an
IsaacGym SDF resolution/complexity limit rather than a mesh defect.

**Not attempted (out of scope for this pass):** mesh decimation of
`cooling_manifold/1.obj`, or finding/setting a per-asset SDF resolution or
voxel-spacing override. Whoever picks this up next should start there rather
than re-deriving the root cause.

---

## What's actually left

1. **Fix the `cooling_manifold` SDF crash** (Finding 5) — mesh simplification
   of `cooling_manifold/1.obj`, or an SDF resolution/spacing override for this
   asset (check `sim.physx` in `FabricaBase.yaml` and how/where SDF resolution
   is threaded through asset options).
2. **Run full-scale specialist training** (`train_assembly_specialist.sh`,
   1024 envs / 1500 iterations) for `plumbers_block` and `cooling_manifold` —
   not run this pass; only smoke-tested at `numEnvs=1` (`plumbers_block`
   clean, `cooling_manifold` blocked by #1). This is a long (~hour+ per
   assembly), GPU/CPU-heavy job — worth checking the machine isn't mid another
   heavy job (this one is shared with live KUKA hardware sessions) before
   kicking it off.
3. **Optional:** a genuine non-headless visual double-check of T3.9/H2 (mesh
   solidity + base pose) — this pass did that via headless camera capture
   instead of the live viewer, specifically to avoid interrupting a
   concurrent hardware session on the console. See the companion quickstart
   ([`kuka_gui_training_debug_quickstart.md`](kuka_gui_training_debug_quickstart.md))
   for how to do the GUI version safely when the console is free.
4. Everything else in the original H0–H7 list is done — see
   [`kuka_learning_pipeline_port_implementation.md`](kuka_learning_pipeline_port_implementation.md)'s
   checklist for the full record.
