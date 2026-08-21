"""Audit cached dual-arm grasp pairs with the configured or exact geometry.

This is intentionally a read-only diagnostic for an existing ``grasps.pkl``.
It reruns the same pair compatibility test used by ``run_grasp_arm_gen.py``.
With ``--exact-move-geometry`` the moving robot/gripper uses its undilated
collision meshes, allowing us to distinguish a true collision from rejection
caused only by the planner's additional safety buffer.
"""

import argparse
import os
import pickle
import sys

import trimesh


project_base_dir = os.path.abspath(
    os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
)
sys.path.append(project_base_dir)

from planning.robot.geometry import load_arm_meshes
from planning.run_grasp_arm_gen import GraspArmGenerator


def use_exact_move_geometry(generator):
    manager = trimesh.collision.CollisionManager()
    for name, mesh in generator.gripper_meshes.items():
        manager.add_object(name, mesh)
        manager.add_object(name + "_open", mesh)
    for name, mesh in load_arm_meshes(generator.arm_type, generator.asset_folder).items():
        manager.add_object(name, mesh)
    generator.col_manager_move_buffered = manager


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--assembly-dir", required=True)
    parser.add_argument("--log-dir", required=True)
    parser.add_argument("--move-part", required=True)
    parser.add_argument("--hold-part", required=True)
    parser.add_argument("--exact-move-geometry", action="store_true")
    parser.add_argument("--verbose", action="store_true")
    args = parser.parse_args()

    with open(os.path.join(args.log_dir, "precedence.pkl"), "rb") as fp:
        precedence = pickle.load(fp)
    with open(os.path.join(args.log_dir, "grasps.pkl"), "rb") as fp:
        cache = pickle.load(fp)

    settings = cache.get("settings", {})
    has_ft_sensor = cache.get("ft_sensor", {"move": False, "hold": False})
    generator = GraspArmGenerator(
        os.path.join(project_base_dir, "assets"),
        args.assembly_dir,
        precedence,
        gripper_type=cache["gripper"],
        arm_type=cache["arm"],
        has_ft_sensor=has_ft_sensor,
        seed=0,
        n_surface_pt=settings.get("n_surface_pt", 200),
        n_angle=settings.get("n_angle", 10),
        antipodal_thres=settings.get("antipodal_thres", 0.95),
        ik_optimizer=settings.get("optimizer", "least_squares"),
        ik_regularization=1.0,
        offset_delta=settings.get("offset_delta", 0.0),
        reduced_limit=0.1,
    )
    # Keep this attribute explicit: it is useful to other audit tools and avoids
    # coupling the exact-geometry manager to a second mesh load in the future.
    generator.asset_folder = os.path.join(project_base_dir, "assets")

    if args.exact_move_geometry:
        use_exact_move_geometry(generator)

    move_grasps = cache["grasps"][args.move_part]["move"]
    hold_grasps = cache["grasps"][args.hold_part]["hold"]
    move_metadata_blocked = sum(
        args.hold_part in grasp_path[0].parts_in_collision_move
        for grasp_path in move_grasps
    )
    hold_metadata_blocked = sum(
        args.move_part in grasp.parts_in_collision_hold["move"]
        for grasp in hold_grasps
    )

    feasible_pairs = []
    for grasp_path in move_grasps:
        _, pairs = generator.check_grasp_id_pair_feasible_batch(
            grasp_path, hold_grasps, verbose=args.verbose
        )
        feasible_pairs.extend(pairs)

    mode = "exact" if args.exact_move_geometry else "buffered"
    print(f"mode={mode}")
    print(f"move_grasps={len(move_grasps)}")
    print(f"hold_grasps={len(hold_grasps)}")
    print(f"move_metadata_blocked={move_metadata_blocked}")
    print(f"hold_metadata_blocked={hold_metadata_blocked}")
    print(f"feasible_pairs={len(feasible_pairs)}")
    for move_id, hold_id in feasible_pairs[:20]:
        print(f"pair={move_id},{hold_id}")


if __name__ == "__main__":
    main()
