# Fabrica AI Coding Agent Instructions

This document provides context to help AI coding agents navigate the `Fabrica-pdz` robotic assembly codebase.

## Environment

All planning, simulation, rendering, and real-robot code runs under the **`fabrica` conda environment** (`conda activate fabrica`). The only exception is `learning/`, which requires a separate `isaacgym` conda environment (Python 3.10).

## System Architecture & Data Flow

Fabrica is a multi-step robotic assembly pipeline with five major independent but connected sub-systems. **Data primarily flows between these systems via the `logs/<EXP_NAME>/<ASSEMBLY>` directory.**

1. **Planning (`planning/`)**: The core classical planning pipeline for multi-part assembly.
   - **Stages**: Runs sequentially through precedence → grasp generation → sequence planning → sequence optimization → fixture generation → arm motion planning.
   - **Entrypoint**: Use `bash ./planning/run_planning.sh <EXP_NAME> <ASSEMBLY>` to run the full pipeline instead of individual scripts.
   - **Configuration**: Robot configurations live in `planning/robot/workcell.py` and `planning/robot/geometry.py`.
2. **Learning (`learning/`)**: Isaac Gym-based reinforcement learning policies for assembly.
   - **Warning**: Requires a separate conda environment (`isaacgym`) running Python 3.10 with early PyTorch versions, isolated from the main `fabrica` environment to avoid dependency conflicts.
   - Built around the `isaacgymenvs` architecture.
3. **Simulation (`simulation/`)**: C++/Pybind11 based simulation engine (RedMax).
   - Must be installed via `pip install ./simulation`. If C++ source files in `simulation/` change, the module must be re-installed/re-compiled.
4. **Rendering (`rendering/`)**: Visualization of results.
   - Powered by Blender (`bpy`), which dictates Python version requirements (<= 3.11).
   - Use `rendering/run_rendering_blender.sh` or `rendering/run_rendering_opengl.sh` for visualizations. Both take `<log-root> <assembly>` and default to `logs/<log-root>/<assembly>`; when the plan dir has a different basename pass `--run <basename>` or `--log-dir <path>`. Add `--paused` (OpenGL) for the interactive viewer instead of an MP4.
5. **Real Robot (`real_robot/`)**: Hardware execution using Franka Emika Panda.
   - Calibration is extremely tight. If altering reachability or camera viewpoints, check the hardcoded poses in `real_robot/robot_interface.py` (e.g., initial reset poses).
   - Includes VLM integration for error recovery (prompts in `real_robot/run.py`).

## Assembly Mesh Conventions (`assets/fabrica/`)

Each subdirectory under `assets/fabrica/` (e.g. `beam/`, `car/`, `custom1/`) is a single assembly. Each assembly contains:

- **Part meshes** (`0.obj`, `1.obj`, …): One `.obj` file per rigid body part, named by integer ID.
- **Pre-computed SDFs** (`0.sdf`, `1.sdf`, …): Signed distance fields used by the RedMax simulation engine for collision and feasibility checks.
- **Optional `config.json`**: May contain:
  - `"contact_eps"`: Override for the contact proximity threshold (default `0.1` cm).
  - Per-part `"final_state"` transforms: A 3-vector `[tx, ty, tz]` or 6-vector `[tx, ty, tz, rx, ry, rz]` (Euler XYZ) that positions the part into its assembled pose via `get_transform_matrix()` in `assets/transform.py`.
  - `"precedence"`: Manually specified assembly ordering constraints.

**Critical coordinate-system detail:** All part `.obj` meshes are defined in a **common assembled-state frame**. When loaded with `transform='final'` (the default in the planning pipeline), any per-part `final_state` from `config.json` is applied to adjust the mesh. Without a `final_state` entry, the raw mesh vertices already sit at the correct assembled position. This means **the mesh origin is typically not at the center or edge of the individual part geometry** — it is at the shared assembly origin. Parts interlock and touch when all meshes are loaded together without any transform. The assembly is then offset to the robot workcell by `get_assembly_center(arm_type)` (defined in `planning/robot/workcell.py`), which shifts all parts by a constant vector (e.g. `[0, -15, 0]` cm for panda).

## Planning Pipeline in Detail

The planning pipeline (`planning/`) converts a set of assembled-state meshes into a complete set of collision-free robot arm motions. The entry point is `run_planning.sh` which runs six stages sequentially:

```
meshes ─► precedence ─► grasps + IK ─► sequence ─► optimization ─► fixtures ─► arm motions
```

### Stage 1 — Precedence & Path Planning (`run_preced_plan.py`)

Determines **which parts can be removed and in what order** by attempting disassembly in simulation.

- Uses the RedMax physics engine (`planning/sequence/physics_planner.py`) to try pulling each part out along 6 cardinal directions (±X, ±Y, ±Z) with increasing force magnitudes (10 → 25 → 50 → 100 N).
- For each part, `check_assemblable_parallel()` (in `planning/sequence/feasibility_check.py`) runs a physics simulation: a force is applied to the part while all other parts are held fixed, and the simulator checks whether the part separates without violating collision thresholds.
- Parts that can be removed form a **precedence tier**. The algorithm repeats on the remaining parts, building a layered tier structure from outermost to base.
- Parts touching the ground are placed in the last tier (base parts).
- The tiers are converted into a **directed precedence graph** (`networkx.DiGraph`) where edges encode "must disassemble A before B" constraints. The graph also stores each part's disassembly path (waypoints), center of mass, and contact points between adjacent parts.
- Path collision checking (`check_path_collision`) adds additional precedence edges when one part's disassembly path intersects another part's geometry.
- Output: `logs/<EXP>/<ASSEMBLY>/precedence.pkl` — a pickled `DiGraph` with per-node attributes: `action`, `path`, `parts_before`, `parts_after`, `com`.

### Stage 2 — Grasp & Arm IK Generation (`run_grasp_arm_gen.py`)

Generates collision-free gripper grasps and solves inverse kinematics for every part.

- **Antipodal grasp sampling**: For each part mesh (positioned in its final assembled pose + assembly center offset), surface points are sampled and tested for antipodal alignment. Pairs of surface points whose normals are sufficiently opposed (threshold ~0.95) become grasp candidates.
- For each antipodal pair, multiple gripper orientations are generated by rotating around the grasp axis (`n_angle` samples, default 10).
- **Feasibility filtering** (`GraspArmGenerator.check_grasp_feasible()`): Each candidate grasp is tested along the part's disassembly path at multiple timesteps:
  - Gripper meshes (with safety buffers on fingers ±0.25 cm, knuckles/hand ±1.0 cm) are collision-checked against: the ground plane, a fixture bounding box, the grasped part itself, and all other assembly parts.
  - Collisions with parts that are already removed (according to precedence) invalidate the grasp; collisions with parts removed later are recorded as `parts_in_collision`.
  - A retract pose (gripper opened slightly further, pulled back along the approach direction) is also verified.
- **IK solving**: For each feasible grasp, the arm joint configuration is computed via inverse kinematics (`get_arm_chain()` from `planning/robot/util_arm.py`). The arm meshes (buffered ±1.0 cm) are collision-checked against parts and a safety bounding box around the workcell.
- Output: `logs/<EXP>/<ASSEMBLY>/grasps.pkl` — contains per-part lists of `Grasp` objects (each storing `pos`, `quat`, `open_ratio`, `arm_q`, `parts_in_collision`, `pos_retract`, etc.) plus gripper/arm type metadata.

### Stage 3 — Sequence Planning (`run_seq_plan.py`)

Finds a valid **disassembly ordering** that respects precedence and grasp feasibility.

- Uses a DFS-based tree search. Each tree node represents a set of remaining parts; each edge represents removing one part using a subset of valid grasps.
- At each node, candidate parts are those whose precedence predecessors are already removed, and whose removal does not disconnect the contact graph (computed from part-to-part proximity via `get_contact_graph()`).
- A grasp is valid for a given disassembly step only if its `parts_in_collision` set doesn't overlap with parts still present.
- The search backtracks when no valid grasp/part combination exists at a node.
- Output: `logs/<EXP>/<ASSEMBLY>/tree.pkl` — a `DiGraph` encoding all explored disassembly sequences with feasibility annotations on nodes and edges.

### Stage 4 — Sequence Optimization (`run_seq_opt.py`)

Selects the **best grasp** for each disassembly step from the tree found in Stage 3.

- Converts the part-level disassembly tree into a grasp-level tree, where each edge represents a specific grasp choice.
- Scores grasps based on multiple criteria (e.g. grasp quality, collision margin).
- Produces an optimized tree with a single best sequence.
- Output: `logs/<EXP>/<ASSEMBLY>/tree_opt.pkl`.

### Stage 5 — Fixture Generation (`run_fixture_gen.py`)

Generates 3D-printable **fixture trays** that hold each part in a known pickup pose.

- For each part in the assembly sequence, computes a pickup orientation by aligning the gripper approach direction to a canonical downward direction.
- Uses 2D rectangle bin-packing (`rectpack`) to lay out the individual part molds onto fixture boards with configurable board dimensions (`get_board_dx()` = 2.5 cm grid).
- Each mold is created by boolean-differencing the part mesh (with offsets) from a box, adding countersunk screw holes for mounting.
- The fixture is placed in the workcell at `get_fixture_min_y(arm_type)` and collision-checked against the gripper during planning.
- Output: `logs/<EXP>/<ASSEMBLY>/fixture/` — contains `fixture.obj` (mesh), `pickup.json` (per-part 6-DOF pickup poses), and per-part mold meshes.

### Stage 6 — Arm Motion Planning (`run_motion_plan.py`)

Plans the full **collision-free robot arm trajectory** for the forward assembly sequence.

- Reverses the disassembly sequence to produce a forward assembly order.
- For each assembly step:
  1. Computes IK for the pickup pose (part in fixture) and the final assembled pose.
  2. Plans arm motions between: rest → pickup (with retract) → transport → assembled pose → retract → rest.
  3. Uses `ArmMotionPlanner` (in `planning/robot/motion_plan_arm.py`) which implements RRT-based collision-free path planning in joint space with the robot arm, gripper, fixture, ground, and all parts as obstacles.
  4. Joint trajectories are interpolated respecting velocity limits (linear 5 cm/s, angular 1 rad/s at 30 fps) and post-processed to avoid unnecessary full-rotation wrapping.
- Supported robot setups (selected via `run_planning.sh` third argument):
  - `panda`: Franka Emika Panda arm + Panda gripper
  - `panda-robotiq`: Panda arm + Robotiq-140 gripper
  - `xarm7`: xArm7 + Robotiq-140 gripper + FT sensor
  - `ur5e`: UR5e + Robotiq-85 gripper
- Output: `logs/<EXP>/<ASSEMBLY>/motion.pkl` — full command sequence of arm joint configurations, gripper open ratios, and task labels for each motion segment.

### Batch Processing

Every stage has a `_batch.py` counterpart (e.g. `run_preced_plan_batch.py`) and is orchestrated by `run_planning_batch.sh` to process all assemblies under a directory in parallel.

## Key Developer Workflows & Commands

- **Executing entire planning stack** (requires `conda activate fabrica`):
  ```bash
  bash ./planning/run_planning.sh EXP_NAME ASSEMBLY_NAME [SETUP] [ASSEMBLY_DIR]
  # SETUP: panda (default), panda-robotiq, xarm7, ur5e
  # ASSEMBLY_DIR: fabrica (default) — subdirectory under assets/
  ```
- **Batch mode** (all assemblies in a directory):
  ```bash
  bash ./planning/run_planning_batch.sh EXP_NAME [SETUP] [ASSEMBLY_DIR]
  ```
- **Compiling / Installing Sub-modules**:
  The project is somewhat monorepo-like, where internal directories act as distinct Python packages. When updating C++ simulation code or rendering logic, run:
  ```bash
  pip install -e ./simulation  # Local editable install (for simulation changes)
  ```

## Project-Specific Coding Conventions

- **Module Imports**: Avoid relative imports (`..`). Most top-level scripts dynamically append to the path to resolve root-level imports.
  ```python
  import os, sys
  sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))
  ```
  *When creating new scripts in subdirectories, replicate this pattern to gain access to module paths.*
- **Arguments Paradigm**: Argument parsing is typically done manually via `argparse` across all components (except `isaacgymenvs` which uses Hydra configs, e.g., `task=FabricaTaskAssemble`). When modifying `real_robot/` or `planning/` scripts, surface configurations via `argparse`.
- **Parallel Processing**: Found mostly in `planning/` and simulation caching, managed via `--num-proc` and usually utilizing `multiprocessing`. When writing expensive operations, leverage `utils.parallel`.
- **Units**: All spatial values in the planning pipeline are in **centimeters**. Board grid spacing is 2.5 cm (`get_board_dx()`). Speed limits are in cm/s and rad/s.