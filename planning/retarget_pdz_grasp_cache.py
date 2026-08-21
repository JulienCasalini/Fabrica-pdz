"""Retarget a validated full-PDZ grasp cache to another pad thickness variant.

The flange pose of a parallel-jaw grasp is independent of pad thickness, while
the required prismatic closure is not.  This tool preserves the sampled grasp
poses/IDs, converts their open ratios from the source pad gap to the target pad
gap, and then re-runs individual grasp feasibility, IK, retract, and all dual-arm
pair collision checks with the target meshes.  It is deterministic and avoids
having reliability depend solely on rediscovering rare wrist-roll samples.
"""

import argparse
import copy
import json
import os
import pickle
import sys
from time import time


project_base_dir = os.path.abspath(
    os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
)
sys.path.append(project_base_dir)

from planning.robot.geometry import (
    PDZ_JAW_TRAVEL,
    get_pdz_pad_gap_closed,
    get_pdz_pad_thickness,
)
from planning.robot.workcell import (
    get_assembly_center,
    get_fixture_blocking_height,
    get_fixture_min_y,
    get_table_bounds,
)
from planning.run_grasp_arm_gen import GraspArmGenerator
from utils.parallel import parallel_execute


def _base_candidates(part_grasps):
    """Return one assembled-pose grasp and its validated IK arm per ID."""
    candidates = {}
    for grasp in part_grasps["hold"]:
        candidates[grasp.grasp_id] = (grasp, "hold")
    # Prefer a moving-arm seed when both records exist. Moving grasps must also
    # track the insertion path, making this the more constrained IK branch.
    for path in part_grasps["move"]:
        if path:
            candidates[path[0].grasp_id] = (path[0], "move")
    return [candidates[key] for key in sorted(candidates)]


def _convert_open_ratio(grasp, source_gripper, target_gripper):
    grasp = copy.deepcopy(grasp)
    width = (
        get_pdz_pad_gap_closed(source_gripper)
        + 2 * PDZ_JAW_TRAVEL * grasp.open_ratio
    )
    grasp.open_ratio = (
        width - get_pdz_pad_gap_closed(target_gripper)
    ) / (2 * PDZ_JAW_TRAVEL)
    if grasp.open_ratio < 0.0 or grasp.open_ratio > 0.95:
        return None
    return grasp


def retarget_cache(
    assembly_dir,
    precedence_path,
    source_cache_path,
    output_cache_path,
    target_gripper,
    num_proc,
):
    with open(precedence_path, "rb") as fp:
        precedence = pickle.load(fp)
    with open(source_cache_path, "rb") as fp:
        source = pickle.load(fp)

    source_gripper = source["gripper"]
    if not source_gripper.startswith("pdz") or not target_gripper.startswith("pdz"):
        raise ValueError("source and target grippers must both be PDZ variants")
    if "-mech" in source_gripper or "-mech" in target_gripper:
        raise ValueError("mechanism-only PDZ variants are not accepted for full-plan retargeting")

    generator = GraspArmGenerator(
        os.path.join(project_base_dir, "assets"),
        assembly_dir,
        precedence,
        gripper_type=target_gripper,
        arm_type=source["arm"],
        has_ft_sensor=source["ft_sensor"],
        seed=0,
        n_surface_pt=source.get("settings", {}).get("n_surface_pt", 200),
        n_angle=source.get("settings", {}).get("n_angle", 10),
        antipodal_thres=source.get("settings", {}).get("antipodal_thres", 0.95),
        ik_optimizer=source.get("settings", {}).get("optimizer", "least_squares"),
        ik_regularization=1.0,
        offset_delta=source.get("settings", {}).get("offset_delta", 0.0),
        reduced_limit=0.1,
    )

    t_start = time()
    grasps = {}
    converted_count = 0
    rejected_width_count = 0
    for part_id, part_grasps in source["grasps"].items():
        candidates = []
        for grasp, seed_arm_type in _base_candidates(part_grasps):
            converted = _convert_open_ratio(
                grasp, source_gripper, target_gripper
            )
            if converted is None:
                rejected_width_count += 1
            else:
                converted._retarget_seed_arm_type = seed_arm_type
                candidates.append(converted)
                converted_count += 1

        checked = {"move": [], "hold": []}
        tasks = [(grasp, part_id, False) for grasp in candidates]
        for result in parallel_execute(
            generator.check_grasp_feasible,
            tasks,
            num_proc=min(num_proc, max(len(tasks), 1)),
            show_progress=False,
        ):
            if result is None:
                continue
            if result["move"] is not None:
                checked["move"].append(result["move"])
            if result["hold"] is not None:
                checked["hold"].append(result["hold"])
        grasps[part_id] = checked

    pairs = generator.filter_grasp_id_pairs_all(
        grasps, n_proc=num_proc, verbose=False
    )
    output = {
        "gripper": target_gripper,
        "arm": source["arm"],
        "ft_sensor": source["ft_sensor"],
        "grasps": grasps,
        "grasp_id_pairs": pairs,
        "settings": {
            **source.get("settings", {}),
            "retargeted_from": source_cache_path,
            "source_gripper": source_gripper,
            "converted_candidates": converted_count,
            "rejected_by_target_width": rejected_width_count,
            "retarget_time": round(time() - t_start, 2),
            "assembly_center_cm": get_assembly_center(source["arm"]).tolist(),
            "fixture_min_y_cm": get_fixture_min_y(source["arm"]),
            "fixture_blocking_height_cm": get_fixture_blocking_height(source["arm"]),
            "table_bounds_cm": None if get_table_bounds(source["arm"]) is None else [
                bound.tolist() for bound in get_table_bounds(source["arm"])
            ],
            "target_pad_thickness_cm": get_pdz_pad_thickness(target_gripper),
            "target_closed_gap_cm": get_pdz_pad_gap_closed(target_gripper),
        },
    }
    os.makedirs(os.path.dirname(output_cache_path), exist_ok=True)
    with open(output_cache_path, "wb") as fp:
        pickle.dump(output, fp)

    stats_path = os.path.join(os.path.dirname(output_cache_path), "stats.json")
    if os.path.exists(stats_path):
        with open(stats_path, "r") as fp:
            stats = json.load(fp)
        stats["grasp_retarget"] = {
            "success": True,
            "source_gripper": source_gripper,
            "target_gripper": target_gripper,
            "converted_candidates": converted_count,
            "rejected_by_target_width": rejected_width_count,
            "time": output["settings"]["retarget_time"],
        }
        with open(stats_path, "w") as fp:
            json.dump(stats, fp)

    print(f"source_gripper={source_gripper}")
    print(f"target_gripper={target_gripper}")
    print(f"converted_candidates={converted_count}")
    print(f"rejected_by_target_width={rejected_width_count}")
    for part_id in sorted(grasps):
        print(
            f"part={part_id} move={len(grasps[part_id]['move'])} "
            f"hold={len(grasps[part_id]['hold'])}"
        )


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--assembly-dir", required=True)
    parser.add_argument("--precedence", required=True)
    parser.add_argument("--source-cache", required=True)
    parser.add_argument("--output-cache", required=True)
    parser.add_argument("--target-gripper", default="pdz", choices=["pdz", "pdz-14"])
    parser.add_argument("--num-proc", type=int, default=24)
    args = parser.parse_args()
    retarget_cache(
        args.assembly_dir,
        args.precedence,
        args.source_cache,
        args.output_cache,
        args.target_gripper,
        args.num_proc,
    )
