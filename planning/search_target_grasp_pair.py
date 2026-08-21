"""Search grasp sampling seeds for one difficult dual-arm part pair."""

import argparse
import os
import pickle
import sys


project_base_dir = os.path.abspath(
    os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
)
sys.path.append(project_base_dir)

from planning.run_grasp_arm_gen import GraspArmGenerator
from utils.parallel import parallel_execute


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--assembly-dir", required=True)
    parser.add_argument("--precedence", required=True)
    parser.add_argument("--move-part", required=True)
    parser.add_argument("--hold-part", required=True)
    parser.add_argument("--gripper", default="pdz-14")
    parser.add_argument("--arm", default="kuka")
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--n-surface-pt", type=int, default=200)
    parser.add_argument("--n-angle", type=int, default=10)
    parser.add_argument("--max-n-grasp", type=int, default=250)
    parser.add_argument("--num-proc", type=int, default=12)
    parser.add_argument("--output", help="optional pickle containing a successful pair")
    args = parser.parse_args()

    with open(args.precedence, "rb") as fp:
        precedence = pickle.load(fp)

    generator = GraspArmGenerator(
        os.path.join(project_base_dir, "assets"),
        args.assembly_dir,
        precedence,
        gripper_type=args.gripper,
        arm_type=args.arm,
        has_ft_sensor={"move": False, "hold": False},
        seed=args.seed,
        n_surface_pt=args.n_surface_pt,
        n_angle=args.n_angle,
        antipodal_thres=0.95,
        ik_optimizer="least_squares",
        ik_regularization=1.0,
        offset_delta=0.0,
        reduced_limit=0.1,
    )

    move_result = generator.generate_grasps(
        args.move_part,
        max_n_grasp=args.max_n_grasp,
        n_proc=args.num_proc,
        verbose=False,
    )
    hold_result = generator.generate_grasps(
        args.hold_part,
        max_n_grasp=args.max_n_grasp,
        n_proc=args.num_proc,
        verbose=False,
    )
    move_grasps = move_result["move"]
    hold_grasps = hold_result["hold"]

    tasks = [(grasp_path, hold_grasps, False) for grasp_path in move_grasps]
    feasible_pairs = []
    for _, pairs in parallel_execute(
        generator.check_grasp_id_pair_feasible_batch,
        tasks,
        num_proc=args.num_proc,
        show_progress=False,
    ):
        feasible_pairs.extend(pairs)

    print(f"seed={args.seed}")
    print(f"move_grasps={len(move_grasps)}")
    print(f"hold_grasps={len(hold_grasps)}")
    print(f"feasible_pairs={len(feasible_pairs)}")
    for move_id, hold_id in feasible_pairs[:20]:
        print(f"pair={move_id},{hold_id}")

    if args.output and feasible_pairs:
        move_id, hold_id = feasible_pairs[0]
        move_grasp = next(g for g in move_grasps if g[0].grasp_id == move_id)
        hold_grasp = next(g for g in hold_grasps if g.grasp_id == hold_id)
        with open(args.output, "wb") as fp:
            pickle.dump(
                {
                    "assembly_dir": args.assembly_dir,
                    "gripper": args.gripper,
                    "arm": args.arm,
                    "seed": args.seed,
                    "move_part": args.move_part,
                    "hold_part": args.hold_part,
                    "move_grasp": move_grasp,
                    "hold_grasp": hold_grasp,
                },
                fp,
            )


if __name__ == "__main__":
    main()
