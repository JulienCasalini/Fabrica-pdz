"""Merge independently validated grasp caches with collision-safe ID remapping."""

import argparse
import copy
import os
import pickle
import sys


project_base_dir = os.path.abspath(
    os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
)
sys.path.append(project_base_dir)


def next_id(grasp_groups, move):
    ids = []
    if move:
        ids = [path[0].grasp_id for path in grasp_groups]
    else:
        ids = [grasp.grasp_id for grasp in grasp_groups]
    return max(ids, default=-1) + 1


def merge_cache(base, extra, source):
    for key in ("gripper", "arm", "ft_sensor"):
        if base[key] != extra[key]:
            raise ValueError(f"cache mismatch for {key}: {base[key]} != {extra[key]}")
    if set(base["grasps"]) != set(extra["grasps"]):
        raise ValueError("cache part sets differ")

    move_maps = {}
    hold_maps = {}
    for part_id in base["grasps"]:
        base_part = base["grasps"][part_id]
        extra_part = extra["grasps"][part_id]

        move_maps[part_id] = {}
        move_id = next_id(base_part["move"], move=True)
        for path in copy.deepcopy(extra_part["move"]):
            old_id = path[0].grasp_id
            if old_id not in move_maps[part_id]:
                move_maps[part_id][old_id] = move_id
                move_id += 1
            for grasp in path:
                grasp.grasp_id = move_maps[part_id][old_id]
            base_part["move"].append(path)

        hold_maps[part_id] = {}
        hold_id = next_id(base_part["hold"], move=False)
        for grasp in copy.deepcopy(extra_part["hold"]):
            old_id = grasp.grasp_id
            if old_id not in hold_maps[part_id]:
                hold_maps[part_id][old_id] = hold_id
                hold_id += 1
            grasp.grasp_id = hold_maps[part_id][old_id]
            base_part["hold"].append(grasp)

    for (move_part, hold_part), pairs in extra["grasp_id_pairs"].items():
        remapped = [
            (move_maps[move_part][move_id], hold_maps[hold_part][hold_id])
            for move_id, hold_id in pairs
        ]
        base["grasp_id_pairs"].setdefault((move_part, hold_part), []).extend(
            remapped
        )

    base.setdefault("settings", {}).setdefault("merged_sources", []).append(source)


def write_stats(cache, path):
    with open(path, "w") as fp:
        fp.write("--- grasp stats ---\n")
        for part_id, part_grasps in cache["grasps"].items():
            fp.write(
                f"part {part_id}: {len(part_grasps['move'])} move + "
                f"{len(part_grasps['hold'])} hold\n"
            )
        fp.write("--- grasp pair stats ---\n")
        for pair, grasp_pairs in cache["grasp_id_pairs"].items():
            fp.write(f"part pair {pair[0]}-{pair[1]}: {len(grasp_pairs)}\n")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", required=True)
    parser.add_argument("--stats-output")
    parser.add_argument("inputs", nargs="+")
    args = parser.parse_args()

    with open(args.inputs[0], "rb") as fp:
        merged = pickle.load(fp)
    merged = copy.deepcopy(merged)
    merged.setdefault("settings", {})["merged_sources"] = [args.inputs[0]]

    for path in args.inputs[1:]:
        with open(path, "rb") as fp:
            extra = pickle.load(fp)
        merge_cache(merged, extra, path)

    os.makedirs(os.path.dirname(os.path.abspath(args.output)), exist_ok=True)
    with open(args.output, "wb") as fp:
        pickle.dump(merged, fp)
    if args.stats_output:
        write_stats(merged, args.stats_output)

    print(f"output={args.output}")
    print(f"sources={len(args.inputs)}")
    for part_id, part_grasps in merged["grasps"].items():
        print(
            f"part={part_id} move={len(part_grasps['move'])} "
            f"hold={len(part_grasps['hold'])}"
        )


if __name__ == "__main__":
    main()
