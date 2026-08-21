"""Densely validate insertion segments in an exported dual-arm motion plan.

Transport and switch paths are validated sample-by-sample while they are planned.
Insertion paths intentionally permit the carried part to contact the growing
assembly, so this replay checks the two collision classes that remain meaningful:

1. robot/gripper versus every static part, fixture, workcell, and the other arm;
2. carried part versus loose parts, fixture/ground, and the other arm.

Only carried-part contact with already assembled parts is omitted.
"""

import argparse
import json
import os
import pickle
import sys

import numpy as np
import trimesh


project_base_dir = os.path.abspath(
    os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
)
sys.path.append(project_base_dir)

from assets.load import load_pos_quat_dict
from assets.transform import get_transform_matrix, get_transform_matrix_quat
from planning.robot.geometry import load_part_meshes
from planning.robot.motion_plan_arm import ArmMotionPlanner
from planning.robot.util_arm import get_arm_chain
from planning.robot.workcell import get_assembly_center, get_dual_arm_box, get_table_bounds
from planning.run_motion_plan import get_pickup_gripper_pose, get_transformed_part_meshes
from planning.run_seq_opt import SequenceOptimizer


def validate(assembly_dir, log_dir, verbose=False):
    with open(os.path.join(log_dir, "precedence.pkl"), "rb") as fp:
        precedence = pickle.load(fp)
    with open(os.path.join(log_dir, "grasps.pkl"), "rb") as fp:
        grasps = pickle.load(fp)
    with open(os.path.join(log_dir, "tree_opt.pkl"), "rb") as fp:
        tree = pickle.load(fp)
    with open(os.path.join(log_dir, "motion.pkl"), "rb") as fp:
        motion = pickle.load(fp)

    arm_type = grasps["arm"]
    gripper_type = grasps["gripper"]
    has_ft_sensor = grasps["ft_sensor"]

    sequence, grasp_sequence = SequenceOptimizer(precedence, grasps).get_sequence(tree)
    sequence = sequence[::-1]
    grasp_sequence = grasp_sequence[::-1]

    pos_final, quat_final = load_pos_quat_dict(assembly_dir, transform="final")
    center = get_assembly_center(arm_type)
    pos_final = {part_id: pos + center for part_id, pos in pos_final.items()}
    pose_final = {
        part_id: get_transform_matrix_quat(pos_final[part_id], quat_final[part_id])
        for part_id in pos_final
    }

    part_meshes = load_part_meshes(assembly_dir, transform="none")
    part_meshes = {name[4:]: mesh for name, mesh in part_meshes.items()}
    part_ids = list(part_meshes)
    with open(os.path.join(log_dir, "fixture", "pickup.json")) as fp:
        pose_pickup = {
            part_id: get_transform_matrix(value)
            for part_id, value in json.load(fp).items()
        }
    fixture_mesh = trimesh.load_mesh(
        os.path.join(log_dir, "fixture", "fixture.obj")
    )
    meshes_pickup = get_transformed_part_meshes(part_meshes, pose_pickup)
    meshes_final = get_transformed_part_meshes(part_meshes, pose_final)

    gripper_pickup_pose = {}
    for (part_move, part_hold), (move_grasps, hold_grasp) in zip(
        sequence, grasp_sequence
    ):
        gripper_pickup_pose[part_move] = get_pickup_gripper_pose(
            move_grasps[0], pose_pickup[part_move], pose_final[part_move]
        )
        if part_hold not in gripper_pickup_pose:
            gripper_pickup_pose[part_hold] = get_pickup_gripper_pose(
                hold_grasp, pose_pickup[part_hold], pose_final[part_hold]
            )

    box_move, box_hold = get_dual_arm_box(arm_type)
    chains = {
        "move": get_arm_chain(arm_type, "move"),
        "hold": get_arm_chain(arm_type, "hold"),
    }
    planners = {
        "move": ArmMotionPlanner(
            chains["move"], gripper_type, has_ft_sensor["move"], box_move
        ),
        "hold": ArmMotionPlanner(
            chains["hold"], gripper_type, has_ft_sensor["hold"], box_hold
        ),
    }

    states = {
        "parts": {part_id: "pickup" for part_id in part_ids},
        "move": {"arm": None, "gripper": None},
        "hold": {"arm": None, "gripper": None},
    }
    insertion_segments = 0
    insertion_samples = 0
    intended_ground_contact_samples = 0
    failures = []
    table_bounds = get_table_bounds(arm_type)
    support_footprints = {}
    if table_bounds is not None:
        table_lower, table_upper = table_bounds

        def check_support(label, mesh):
            lower = np.asarray(mesh.bounds[0, :2], dtype=float)
            upper = np.asarray(mesh.bounds[1, :2], dtype=float)
            within = bool(
                np.all(lower >= table_lower - 1e-6)
                and np.all(upper <= table_upper + 1e-6)
            )
            support_footprints[label] = {
                "lower_cm": lower.tolist(),
                "upper_cm": upper.tolist(),
                "within_table": within,
            }
            if not within:
                failures.append({"class": "support_outside_table", "label": label})

        check_support("fixture", fixture_mesh)
        for part_id in part_ids:
            check_support(f"pickup_part_{part_id}", meshes_pickup[part_id])
            check_support(f"final_part_{part_id}", meshes_final[part_id])

    for motion_index, (side, body, path, active_part, task) in enumerate(motion):
        if body == "gripper":
            states[side][body] = path
            continue

        path_active = [np.asarray(q, dtype=float) for q in path]
        if task == "assembly":
            insertion_segments += 1
            insertion_samples += len(path_active)
            other = "hold" if side == "move" else "move"
            other_q_full = chains[other].active_to_full(states[other]["arm"])
            open_ratio = states[side]["gripper"]
            open_ratio_other = states[other]["gripper"]

            meshes_current = {
                part_id: (
                    meshes_final[part_id]
                    if states["parts"][part_id] == "final"
                    else meshes_pickup[part_id]
                )
                for part_id in part_ids
            }
            static_meshes = [
                mesh for part_id, mesh in meshes_current.items()
                if part_id != active_part
            ]
            loose_meshes = [
                meshes_pickup[part_id]
                for part_id in part_ids
                if part_id != active_part
                and states["parts"][part_id] == "pickup"
            ]

            _, _, _, robot_collision = planners[side].get_fns(
                None, None, static_meshes + [fixture_mesh], open_ratio,
                arm_chain_other=chains[other], arm_q_other=other_q_full,
                open_ratio_other=open_ratio_other,
                has_ft_sensor_other=has_ft_sensor[other], buffered=False,
            )
            _, _, _, carried_collision = planners[side].get_fns(
                meshes_pickup[active_part], gripper_pickup_pose[active_part],
                loose_meshes + [fixture_mesh], open_ratio,
                arm_chain_other=chains[other], arm_q_other=other_q_full,
                open_ratio_other=open_ratio_other,
                has_ft_sensor_other=has_ft_sensor[other], buffered=False,
            )

            ground_contact_indices = []
            for sample_index, q in enumerate(path_active):
                if robot_collision(q, buffered=False, move_ground_buffer=False):
                    failures.append({
                        "motion_index": motion_index,
                        "sample_index": sample_index,
                        "part": active_part,
                        "class": "robot_or_gripper",
                    })
                    break
                if carried_collision(q, buffered=False, move_ground_buffer=False):
                    ground_only = not carried_collision(
                        q, buffered=False, move_ground_buffer=False,
                        allow_move_support_contact=True,
                    )
                    final_on_ground = abs(meshes_final[active_part].bounds[0, 2]) < 1e-6
                    if ground_only and final_on_ground:
                        ground_contact_indices.append(sample_index)
                        continue
                    if verbose:
                        _, _, _, carried_collision_debug = planners[side].get_fns(
                            meshes_pickup[active_part], gripper_pickup_pose[active_part],
                            loose_meshes + [fixture_mesh], open_ratio,
                            arm_chain_other=chains[other], arm_q_other=other_q_full,
                            open_ratio_other=open_ratio_other,
                            has_ft_sensor_other=has_ft_sensor[other], buffered=False,
                            verbose=True,
                        )
                        carried_collision_debug(
                            q, buffered=False, move_ground_buffer=False
                        )
                    failures.append({
                        "motion_index": motion_index,
                        "sample_index": sample_index,
                        "part": active_part,
                        "class": "carried_part",
                    })
                    break
            if ground_contact_indices:
                expected_suffix = list(range(ground_contact_indices[0], len(path_active)))
                if ground_contact_indices != expected_suffix:
                    failures.append({
                        "motion_index": motion_index,
                        "part": active_part,
                        "class": "nonterminal_ground_contact",
                        "samples": ground_contact_indices,
                    })
                else:
                    intended_ground_contact_samples += len(ground_contact_indices)

        states[side]["arm"] = path_active[-1]
        if task == "transport" and active_part is not None:
            states["parts"][active_part] = "final"

    all_parts_final = all(state == "final" for state in states["parts"].values())
    report = {
        "success": not failures and all_parts_final,
        "scope": "dense exact insertion replay",
        "insertion_segments": insertion_segments,
        "insertion_samples": insertion_samples,
        "intended_terminal_ground_contact_samples": intended_ground_contact_samples,
        "all_parts_final": all_parts_final,
        "table_bounds_cm": None if table_bounds is None else {
            "lower": table_bounds[0].tolist(),
            "upper": table_bounds[1].tolist(),
        },
        "support_footprints": support_footprints,
        "failures": failures,
    }
    return report


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--assembly-dir", required=True)
    parser.add_argument("--log-dir", required=True)
    parser.add_argument("--output")
    parser.add_argument("--verbose", action="store_true")
    args = parser.parse_args()

    report = validate(args.assembly_dir, args.log_dir, verbose=args.verbose)
    print(json.dumps(report, indent=2))
    if args.output:
        with open(args.output, "w") as fp:
            json.dump(report, fp, indent=2)
    if not report["success"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
