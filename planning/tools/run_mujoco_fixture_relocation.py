"""Run the live-fixture-relocation phase-3 plan in a local MuJoCo preview.

This is deliberately an offline replacement for the lock-on phases of
``live_fixture_relocation_QUICKSTART.md``.  It samples a board pose in the
world frame, writes the same correction JSON the real scanner produces, runs
the existing corrected-plan patcher into a new scratch directory, and plays
that *new* ``motion.pkl`` in MuJoCo.  It never changes the checked-in plan,
fixture pose, ROS state, or robot hardware.

The MuJoCo robot is a lightweight kinematic display model.  The production
patcher remains the authority for IK and collision checks; MuJoCo is used to
exercise and inspect the resulting sequential dual-arm command stream.
"""

from __future__ import annotations

import argparse
import json
import math
import pickle
import subprocess
import tempfile
import time
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Iterable

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation


PROJECT_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_LOG_DIR = PROJECT_ROOT / "logs/kuka_pdz8_cm_aruco/plumbers_block_new_3"
DEFAULT_ASSEMBLY_DIR = PROJECT_ROOT / "assets/fabrica/plumbers_block"
ROS_MUJOCO_PACKAGE = Path(
    "/home/pdzuser/franka_ros2_ws/src/lbr_fri_ros2_stack/lbr_demos/lbr_dual_arm/"
    "lbr_dual_arm_pdz_bringup")

# The requested envelope.  The plan patcher may legitimately reject a sampled
# pose in this whole envelope when a particular pickup is out of reach.
MAX_XY_M = 0.15
MAX_YAW_DEG = 20.0

# Defaults are intentionally well inside the requested envelope.  They give a
# useful first preview on the checked-in fixture, whose pickup IK workspace is
# materially smaller than the patcher's general correction limit.
DEFAULT_SAMPLE_XY_M = 0.01
DEFAULT_SAMPLE_YAW_DEG = 2.0


def sample_board_delta(rng: np.random.Generator, max_xy_m: float,
                       max_yaw_deg: float) -> tuple[float, float, float]:
    """Uniformly sample a square world-frame XY/yaw correction in the bounds."""
    if not 0.0 <= max_xy_m <= MAX_XY_M:
        raise ValueError(f"max_xy_m must be in [0, {MAX_XY_M}]")
    if not 0.0 <= max_yaw_deg <= MAX_YAW_DEG:
        raise ValueError(f"max_yaw_deg must be in [0, {MAX_YAW_DEG}]")
    return (
        float(rng.uniform(-max_xy_m, max_xy_m)),
        float(rng.uniform(-max_xy_m, max_xy_m)),
        float(rng.uniform(-math.radians(max_yaw_deg), math.radians(max_yaw_deg))),
    )


def board_world_pose(nominal_pose_path: Path, dx_m: float, dy_m: float,
                     dyaw_rad: float) -> tuple[np.ndarray, np.ndarray]:
    """Compose the real board's world pose from nominal pose plus scan delta.

    ``fixture_pose_correction.json`` specifies a world-frame translation and a
    world-Z yaw.  Applying yaw on the left is therefore important: it is not a
    board-local rotation and stays consistent with the production patcher.
    """
    nominal = json.loads(nominal_pose_path.read_text(encoding="utf-8"))
    origin = nominal["board_origin"]["world"]
    pos = np.asarray(origin["position_m"], dtype=float) + [dx_m, dy_m, 0.0]
    nominal_quat_xyzw = np.asarray(origin["quaternion_wxyz"], dtype=float)[[1, 2, 3, 0]]
    orientation = Rotation.from_rotvec([0.0, 0.0, dyaw_rad]) * Rotation.from_quat(nominal_quat_xyzw)
    quat_xyzw = orientation.as_quat()
    return pos, quat_xyzw[[3, 0, 1, 2]]  # MuJoCo uses wxyz.


def _arm_xml(name: str, y: float, colour: str) -> str:
    """A seven-hinge display arm; qpos order is exactly motion.pkl A1..A7."""
    body = f'<body name="{name}_base" pos="0 {y} 0.05">'
    for i in range(7):
        axis = "0 0 1" if i % 2 == 0 else "0 1 0"
        length = 0.13 if i < 6 else 0.09
        body += (
            f'<joint name="{name}_A{i + 1}" type="hinge" axis="{axis}" '
            'range="-3.14 3.14" limited="true" damping="1"/>'
            f'<geom type="capsule" fromto="0 0 0 {length} 0 0" size="0.025" rgba="{colour} 1"/>'
            f'<body name="{name}_link_{i + 1}" pos="{length} 0 0">'
        )
    return body + '<geom type="sphere" size="0.035" rgba="0.15 0.15 0.15 1"/>' + '</body>' * 8


def build_model() -> mujoco.MjModel:
    """Build the self-contained visual scene (no external robot assets needed)."""
    xml = f"""
<mujoco model="fixture_relocation_preview">
  <option timestep="0.01" gravity="0 0 -9.81"/>
  <visual><global offwidth="1280" offheight="720"/></visual>
  <worldbody>
    <geom name="floor" type="plane" size="2 2 0.1" rgba="0.16 0.18 0.20 1"/>
    <body name="fixture_board" mocap="true">
      <geom type="box" size="0.16 0.12 0.018" rgba="0.15 0.55 0.95 0.85"/>
      <geom type="box" pos="0.06 0 0.025" size="0.065 0.08 0.012" rgba="0.8 0.5 0.12 1"/>
    </body>
    {_arm_xml("hold", 0.42, "0.2 0.75 0.35")}
    {_arm_xml("move", -0.42, "0.95 0.35 0.25")}
  </worldbody>
</mujoco>
"""
    return mujoco.MjModel.from_xml_string(xml)


def iter_motion_frames(motion: list, stride: int) -> Iterable[tuple[np.ndarray, np.ndarray]]:
    """Yield sequential hold/move joint states from the executor's motion schema."""
    if stride < 1:
        raise ValueError("stride must be >= 1")
    state = {"hold": np.zeros(7), "move": np.zeros(7)}
    for entry in motion:
        actor, kind, value = entry[:3]
        if kind != "arm":
            continue
        path = np.asarray(value, dtype=float)
        if actor not in state or path.ndim != 2 or path.shape[1] != 7:
            raise ValueError(f"invalid arm entry for {actor!r} in motion.pkl")
        indices = list(range(0, len(path), stride))
        if len(path) and indices[-1] != len(path) - 1:
            indices.append(len(path) - 1)
        for i in indices:
            state[actor] = path[i]
            yield state["hold"].copy(), state["move"].copy()


def play_motion(model: mujoco.MjModel, board_pos: np.ndarray, board_quat_wxyz: np.ndarray,
                motion: list, stride: int, realtime: bool, viewer: bool) -> int:
    """Kinematically play a corrected motion stream and return displayed frames."""
    data = mujoco.MjData(model)
    data.mocap_pos[0] = board_pos
    data.mocap_quat[0] = board_quat_wxyz
    hold_addr = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, f"hold_A{i}") for i in range(1, 8)]
    move_addr = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, f"move_A{i}") for i in range(1, 8)]
    hold_qpos = [model.jnt_qposadr[i] for i in hold_addr]
    move_qpos = [model.jnt_qposadr[i] for i in move_addr]

    def apply_frame(hold: np.ndarray, move: np.ndarray) -> None:
        data.qpos[hold_qpos] = hold
        data.qpos[move_qpos] = move
        mujoco.mj_forward(model, data)

    n_frames = 0
    if viewer:
        from mujoco import viewer as mujoco_viewer
        with mujoco_viewer.launch_passive(model, data) as gui:
            for hold, move in iter_motion_frames(motion, stride):
                if not gui.is_running():
                    break
                apply_frame(hold, move)
                gui.sync()
                n_frames += 1
                if realtime:
                    time.sleep(model.opt.timestep)
    else:
        for hold, move in iter_motion_frames(motion, stride):
            apply_frame(hold, move)
            n_frames += 1
    return n_frames


def build_relocated_full_scene(correction: dict, output_scene: Path) -> Path:
    """Generate the established mesh scene and rigidly relocate pickup parts.

    The ROS package owns the complete dual-KUKA/PDZ model, visual meshes, part meshes,
    collision meshes and grasp welds.  The fixture is intentionally omitted: its complex
    collision mesh destabilizes this replay, and the corrected plan has already been
    collision-checked by the Fabrica patcher.  This function writes only a per-run scene.
    """
    if not ROS_MUJOCO_PACKAGE.is_dir():
        raise FileNotFoundError(f"full MuJoCo package missing: {ROS_MUJOCO_PACKAGE}")
    generated_scene = output_scene.with_name("scene_nominal.xml")
    generator = ROS_MUJOCO_PACKAGE / "tools/generate_mujoco_scene.py"
    robot = ROS_MUJOCO_PACKAGE / "config/mujoco/robot/dual_arm_pdz.xml"
    config = ROS_MUJOCO_PACKAGE / "config/plan_selection.yaml"
    command = (
        f"source /opt/ros/humble/setup.bash && "
        f"source /home/pdzuser/franka_ros2_ws/install/setup.bash && "
        f"cd {ROS_MUJOCO_PACKAGE} && PYTHONPATH=. python {generator} "
        f"--plan plumbers_block_new --plan-config {config} --robot {robot} "
        f"--out {generated_scene}"
    )
    subprocess.run(["bash", "-lc", command], check=True)

    dx_m, dy_m, dyaw = (float(correction["dx_m"]), float(correction["dy_m"]),
                        float(correction["dyaw_rad"]))
    nominal = json.loads((DEFAULT_LOG_DIR / "fixture/nominal_world_pose.json").read_text())
    origin_xy = np.asarray(nominal["board_origin"]["world"]["position_m"][:2], dtype=float)
    yaw = Rotation.from_rotvec([0.0, 0.0, dyaw])
    tree = ET.parse(generated_scene)
    for body in tree.findall(".//worldbody/body"):
        name = body.get("name", "")
        if not name.startswith("plumbers_block_part"):
            continue
        pos = np.fromstring(body.get("pos", ""), sep=" ")
        quat = np.fromstring(body.get("quat", ""), sep=" ")
        if pos.shape != (3,) or quat.shape != (4,):
            raise ValueError(f"invalid pose for {name!r} in generated MuJoCo scene")
        pos[:2] = origin_xy + yaw.as_matrix()[:2, :2] @ (pos[:2] - origin_xy) + [dx_m, dy_m]
        quat_xyzw = quat[[1, 2, 3, 0]]
        quat = (yaw * Rotation.from_quat(quat_xyzw)).as_quat()[[3, 0, 1, 2]]
        body.set("pos", " ".join(map(str, pos)))
        body.set("quat", " ".join(map(str, quat)))
    tree.write(output_scene, encoding="utf-8", xml_declaration=True)
    return output_scene


def replay_full_scene(corrected_dir: Path, correction: dict, viewer: bool) -> Path:
    """Replay corrected motion with the established mesh-and-parts MuJoCo executor."""
    scene = build_relocated_full_scene(correction, corrected_dir / "mujoco_scene.xml")
    output = corrected_dir / "mujoco_replay.npz"
    config = ROS_MUJOCO_PACKAGE / "config/plan_selection.yaml"
    command = ["conda", "run", "-n", "mujoco", "env", f"PYTHONPATH={ROS_MUJOCO_PACKAGE}",
               "python", "-m", "lbr_dual_arm_pdz_bringup.mujoco_plan_executor",
               "--scene", str(scene), "--plan", "plumbers_block_new",
               "--plan-config", str(config), "--log-dir", str(corrected_dir),
               "--output", str(output), "--grasp-mode", "weld"]
    if viewer:
        command.append("--visualize")
    subprocess.run(command, cwd=ROS_MUJOCO_PACKAGE, check=True)
    return output


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--log-dir", type=Path, default=DEFAULT_LOG_DIR)
    parser.add_argument("--assembly-dir", type=Path, default=DEFAULT_ASSEMBLY_DIR)
    parser.add_argument("--out-dir", type=Path, default=None,
                        help="fresh phase-3 output directory (default: a new /tmp directory)")
    parser.add_argument("--approved-candidates", type=Path, default=None,
                        help="reviewed candidate JSON from review_fixture_pickup_ik, made for this exact correction")
    parser.add_argument("--correction", type=Path, default=None,
                        help="existing correction JSON (for example, the latest real scan); bypasses random pose generation")
    parser.add_argument("--rng-seed", type=int, default=20260914)
    parser.add_argument("--max-xy-m", type=float, default=DEFAULT_SAMPLE_XY_M,
                        help=f"random XY bound (<= {MAX_XY_M} m; default is a reachable {DEFAULT_SAMPLE_XY_M} m)")
    parser.add_argument("--max-yaw-deg", type=float, default=DEFAULT_SAMPLE_YAW_DEG,
                        help=f"random yaw bound (<= {MAX_YAW_DEG} degrees; default is {DEFAULT_SAMPLE_YAW_DEG})")
    parser.add_argument("--dx-m", type=float, default=None, help="explicit world-frame board X offset")
    parser.add_argument("--dy-m", type=float, default=None, help="explicit world-frame board Y offset")
    parser.add_argument("--yaw-deg", type=float, default=None, help="explicit world-frame board yaw offset")
    parser.add_argument("--serial", action="store_true", help="run phase-3 patcher without worker processes")
    parser.add_argument("--stride", type=int, default=20, help="display every Nth plan waypoint")
    parser.add_argument("--viewer", action="store_true", help="open MuJoCo's interactive viewer")
    parser.add_argument("--realtime", action="store_true", help="sleep at MuJoCo timestep while viewing")
    parser.add_argument("--backend", choices=("full", "placeholder"), default="full",
                        help="full uses the established mesh/parts MuJoCo stack (default); placeholder is legacy")
    args = parser.parse_args()

    explicit = (args.dx_m, args.dy_m, args.yaw_deg)
    if args.correction is not None and any(value is not None for value in explicit):
        parser.error("--correction cannot be combined with --dx-m, --dy-m, or --yaw-deg")
    if any(value is not None for value in explicit) and not all(value is not None for value in explicit):
        parser.error("--dx-m, --dy-m, and --yaw-deg must be supplied together")
    correction: dict | None = None
    if args.correction is not None:
        correction_path_arg = args.correction.resolve()
        if not correction_path_arg.is_file():
            raise FileNotFoundError(f"correction file missing: {correction_path_arg}")
        correction = json.loads(correction_path_arg.read_text(encoding="utf-8"))
        try:
            dx_m, dy_m, dyaw = (float(correction["dx_m"]), float(correction["dy_m"]),
                                 float(correction["dyaw_rad"]))
        except (KeyError, TypeError, ValueError) as exc:
            raise ValueError(f"invalid correction file: {correction_path_arg}") from exc
        correction["simulation_source"] = "external_correction_json"
        correction["simulation_correction_path"] = str(correction_path_arg)
    elif all(value is not None for value in explicit):
        dx_m, dy_m, dyaw = float(args.dx_m), float(args.dy_m), math.radians(float(args.yaw_deg))
        if abs(dx_m) > MAX_XY_M or abs(dy_m) > MAX_XY_M or abs(dyaw) > math.radians(MAX_YAW_DEG):
            parser.error("explicit pose exceeds +/-15 cm XY or +/-20 deg yaw")
    else:
        dx_m, dy_m, dyaw = sample_board_delta(np.random.default_rng(args.rng_seed), args.max_xy_m, args.max_yaw_deg)

    log_dir = args.log_dir.resolve()
    nominal_pose = log_dir / "fixture/nominal_world_pose.json"
    if not nominal_pose.is_file():
        raise FileNotFoundError(f"nominal fixture pose missing: {nominal_pose}")
    if not (log_dir / "motion.pkl").is_file():
        raise FileNotFoundError(f"motion plan missing: {log_dir / 'motion.pkl'}")
    if args.approved_candidates is not None:
        args.approved_candidates = args.approved_candidates.resolve()
        if not args.approved_candidates.is_file():
            raise FileNotFoundError(f"approved candidate file missing: {args.approved_candidates}")
    if args.out_dir is None:
        out_dir = Path(tempfile.mkdtemp(prefix=f"{log_dir.name}_mujoco_phase3_"))
    else:
        out_dir = args.out_dir.resolve()
        if out_dir.exists():
            raise FileExistsError(f"--out-dir must be new: {out_dir}")
        out_dir.mkdir(parents=True)
    if correction is None:
        correction = {
            "source": "mujoco_simulated_board_pose",
            "dx_m": dx_m, "dy_m": dy_m, "dyaw_rad": dyaw,
            "rng_seed": args.rng_seed,
        }
    print(f"simulated board delta: dx={dx_m:+.4f} m dy={dy_m:+.4f} m yaw={math.degrees(dyaw):+.2f} deg")
    print(f"phase 3 scratch: {out_dir}")

    # Import only after argument/fixture checks so --help and simple validation do not
    # initialize the heavy planning stack.
    from planning.patch_motion_for_fixture_correction import patch_motion_for_fixture_correction
    # The patcher requires its output directory to be empty.  Keep its input
    # correction separate until it has completed, then retain a copy beside the
    # generated plan for inspection.
    with tempfile.TemporaryDirectory(prefix="fixture_relocation_mujoco_input_") as input_dir:
        correction_path = Path(input_dir) / "fixture_pose_correction.json"
        correction_path.write_text(json.dumps(correction, indent=2) + "\n", encoding="utf-8")
        patch_motion_for_fixture_correction(
            str(log_dir), str(args.assembly_dir.resolve()), str(correction_path), str(out_dir),
            approved_candidates_path=(None if args.approved_candidates is None
                                      else str(args.approved_candidates)),
            parallel=not args.serial,
        )
    (out_dir / "fixture_pose_correction.json").write_text(
        json.dumps(correction, indent=2) + "\n", encoding="utf-8")
    with (out_dir / "motion.pkl").open("rb") as stream:
        motion = pickle.load(stream)
    if args.backend == "full":
        replay = replay_full_scene(out_dir, correction, args.viewer)
        print(f"Full MuJoCo mesh replay: {replay}")
    else:
        board_pos, board_quat = board_world_pose(nominal_pose, dx_m, dy_m, dyaw)
        frames = play_motion(build_model(), board_pos, board_quat, motion, args.stride,
                             realtime=args.realtime, viewer=args.viewer)
        print(f"Placeholder MuJoCo completed {frames} kinematic frames from corrected motion.pkl")
    print(f"corrected plan: {out_dir / 'motion.pkl'}")


if __name__ == "__main__":
    main()
