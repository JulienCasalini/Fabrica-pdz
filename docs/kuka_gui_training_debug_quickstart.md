# Quickstart: KUKA/PDZ training with the IsaacGym viewer (debug)

Run `learning/isaacgymenvs/train.py` **non-headless** so you can actually
watch the KUKA + PDZ scene: check mesh winding, base pose, grasp/insertion
behavior, open-loop tracking, or a training rollout, live. Companion to
[`kuka_learning_pipeline_port_handoff_2.md`](kuka_learning_pipeline_port_handoff_2.md)
(§ "What's actually left", item 3) and
[`rl_training_env_summary.md`](rl_training_env_summary.md).

**This machine is shared with live KUKA hardware sessions** (ROS control
nodes, camera pipelines, real gripper control observed running concurrently
with the console's GDM session). Opening a viewer window puts it on
whatever's plugged into that session's physical display — check nobody's
using it before you do this (see "Before you start" below). If you can't
confirm that, use the headless camera-capture method at the bottom instead —
it never touches the display.

## TL;DR

```bash
cd ~/Fabrica-pdz/learning/isaacgymenvs
source ~/miniconda3/etc/profile.d/conda.sh && conda activate isaacgym-pdz

# asset-only sanity check (no RL, arm just sits at rest) -- cheapest way to
# eyeball mesh winding + base pose
python train.py task=FabricaTaskAsset task.env.assemblies='["plumbers_block"]' \
  task.env.numEnvs=4 max_iterations=1

# open-loop tracking (welded plug follows the disassembly path, policy ignored)
python train.py task=FabricaFixPlugTaskAssemble task.env.assemblies='["plumbers_block"]' \
  task.env.if_eval=True task.env.openloop=True task.env.residual_action=False \
  test=True task.env.numEnvs=4

# watch a policy train live (slow -- rendering every env every step)
python train.py task=FabricaFixPlugTaskAssemble task.env.assemblies='["plumbers_block"]' \
  task.env.numEnvs=16 max_iterations=200 seed=42
```

Just **drop `headless=True`** from any command in
[`kuka_learning_pipeline_port_handoff.md`](kuka_learning_pipeline_port_handoff.md)
or [`kuka_learning_pipeline_port_implementation.md`](kuka_learning_pipeline_port_implementation.md)
to get the viewer. There's no separate "debug" entry point.

## Before you start

```bash
echo $DISPLAY        # must be set (:0, :1, ...) -- this is the display the window opens on
who                  # or `w` -- see who else is logged into that display/console right now
```

If someone's actively at the physical console, or you're not sure, use the
headless capture method below instead of the live viewer.

## Cutting down what you have to look at

- **`task.env.numEnvs=N`** — the viewer renders every environment in a grid.
  4–16 is plenty for a visual check; the defaults (128–1024) are unusable in
  a viewer and will also try to render every frame, which is slow.
- **`task.env.assemblies='["plumbers_block"]'`** — pin to one assembly instead
  of the full set, so every env shows the same thing.

## Viewer controls

Standard IsaacGym mouse-look + WASD camera navigation, plus these bindings
(`tasks/base/vec_task.py`):

| key | action |
|---|---|
| `ESC` | quit |
| `V` | toggle viewer sync — pause rendering to let physics run at full speed, e.g. to fast-forward to a later point in a long rollout |
| `R` | toggle frame recording — writes PNGs to `recorded_frames/<timestamp>/frame_<step>.png` (relative to `learning/isaacgymenvs/`) for as long as it's on |

## What to actually look at

| check | command | what "correct" looks like |
|---|---|---|
| mesh winding (H2 / T3.9) | `FabricaTaskAsset`, above | KUKA renders solid grey with shading/specular highlights, no inside-out black faces. If inverted: `kuka_options.flip_visual_attachments` in `fabrica_base.py` / `fabrica_fixplug_env.py` (currently `False` — correct for KUKA/PDZ's mesh winding, unlike panda's `.obj`s) |
| base pose | `FabricaTaskAsset`, above | Arm mounted on the table, `kuka_rest_dof_pos`'s "high-elbow arch" visibly curls up and back down to place the flange near the table, pointing down. A wrong `kuka_pos` (`FabricaBase.yaml`) shows up as the arm floating over empty space or clipping through the table. |
| open-loop tracking (H3/H4) | `FabricaFixPlugTaskAssemble ... openloop=True`, above | welded plug visibly follows the disassembly path smoothly; no visible jitter/wind-up. Current baseline still shows persistent ~16 mm tracking error (see handoff #2, Finding 3/4) — don't expect pixel-perfect tracking, that's not what "no wind-up" means. |
| training rollout | `FabricaFixPlugTaskAssemble`, no `test=True`, above | policy visibly attempts the assembly; early on it looks close to random, should look more purposeful after a few hundred iterations |

## When you can't/shouldn't use the viewer: headless camera capture

This is what was actually used for the H2 visual check in this session's
port work, specifically to avoid opening a window on a shared console. It
renders offscreen camera images to disk with **no viewer, no window, no
touch on the live display at all** — safe to run from a script, a remote
session, or alongside someone else's work on the same machine.

```python
import os, sys
os.chdir("/home/pdzuser/Fabrica-pdz/learning/isaacgymenvs")
sys.path.insert(0, "/home/pdzuser/Fabrica-pdz/learning/isaacgymenvs")

import isaacgym  # noqa: F401 -- must import before torch
from isaacgym import gymapi
import torch
from hydra import initialize_config_dir, compose
import isaacgymenvs

ctx = initialize_config_dir(version_base="1.1", config_dir="/home/pdzuser/Fabrica-pdz/learning/isaacgymenvs/cfg")
ctx.__enter__()
cfg = compose(config_name="config", overrides=[
    "task=FabricaTaskAsset",
    "task.env.numEnvs=1",
    'task.env.assemblies=["plumbers_block"]',
    "+task.env.enableCameraSensors=true",   # keeps the graphics device alive under headless=True
    "headless=True",
])
env = isaacgymenvs.make(
    seed=42, task=cfg.task_name, num_envs=1,
    sim_device="cuda:0", rl_device="cuda:0", graphics_device_id=0,
    headless=True, multi_gpu=False, virtual_screen_capture=False,
    force_render=True, cfg=cfg,
)

# env.reset() alone does NOT teleport to kuka_rest_dof_pos -- the real reset
# (reset_idx -> set_dof_state_tensor_indexed) only runs inside step(), gated
# by reset_buf. Step at least once before trusting any body position.
zero_actions = torch.zeros((1, env.num_actions), device=env.device)
for _ in range(30):
    env.step(zero_actions)

gym, sim, e0 = env.gym, env.sim, env.env_ptrs[0]
gripper_pos = env.body_pos[0, 8].detach().cpu().numpy()  # pdz_hand, per fabrica_kuka.urdf joint order

cam_props = gymapi.CameraProperties()
cam_props.width, cam_props.height = 1280, 960
cam = gym.create_camera_sensor(e0, cam_props)
gx, gy, gz = gripper_pos
gym.set_camera_location(cam, e0, gymapi.Vec3(gx + 0.9, gy + 0.7, gz + 0.15), gymapi.Vec3(gx - 0.1, gy, gz - 0.5))
gym.step_graphics(sim)
gym.render_all_camera_sensors(sim)
gym.write_camera_image_to_file(sim, e0, cam, gymapi.IMAGE_COLOR, "/tmp/kuka_check.png")
```

Then `Read` (or `scp`/view) `/tmp/kuka_check.png`.

## Gotchas

- **`env.reset()` is a no-op for the actual physics reset.** `VecTask.reset()`
  (`tasks/base/vec_task.py:426`) only clamps/returns the observation buffer —
  it doesn't call `reset_idx`. The real reset (teleporting DOFs to
  `kuka_rest_dof_pos`, `set_dof_state_tensor_indexed`) happens lazily inside
  `pre_physics_step`, the first time `step()` is called (gated on
  `reset_buf`, which starts nonzero). If you query `body_pos` /
  `robot_base_pos` right after `env.reset()` without ever calling `step()`,
  you'll see the raw URDF spawn pose (all DOFs ≈ 0 → arm fully extended
  vertically), not the intended rest configuration. Always `step()` at least
  once (with zero/small actions) before trusting positions.
- **`enableCameraSensors` must be set** for offscreen camera rendering to
  work under `headless=True` — otherwise `graphics_device_id` is forced to
  `-1` (`tasks/base/vec_task.py:96-99`) and there's no render context at all,
  camera or viewer.
- `hydra.initialize_config_dir`'s context must still be open (don't `__exit__`
  it) when `isaacgymenvs.make(...)` runs — the Fabrica task's
  `_get_task_yaml_params` calls `hydra.compose` again internally and needs
  `GlobalHydra` still initialized.
