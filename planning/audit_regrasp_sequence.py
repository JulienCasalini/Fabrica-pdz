"""Find a sequence when the holder may release/regrasp between operations.

The stock sequence planner requires the same holder grasp to remain compatible
across adjacent operations. This audit keeps every original per-step grasp,
IK, precedence, connectivity, and collision check, but allows a deliberate
holder regrasp between operations.
"""

import argparse
import os
import pickle
import sys

import networkx as nx


project_base_dir = os.path.abspath(
    os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
)
sys.path.append(project_base_dir)

from planning.run_seq_plan import SequencePlanner


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--assembly-dir", required=True)
    parser.add_argument("--log-dir", required=True)
    args = parser.parse_args()

    with open(os.path.join(args.log_dir, "precedence.pkl"), "rb") as fp:
        precedence = pickle.load(fp)
    with open(os.path.join(args.log_dir, "grasps.pkl"), "rb") as fp:
        grasps = pickle.load(fp)

    planner = SequencePlanner(
        os.path.join(project_base_dir, "assets"),
        args.assembly_dir,
        precedence,
        grasps,
        save_sdf=False,
        contact_eps=None,
    )

    explored = set()

    def search(parts):
        parts = tuple(sorted(parts))
        if len(parts) == 1:
            return []
        if parts in explored:
            return None
        explored.add(parts)

        for move_part in parts:
            if set(precedence.nodes[move_part]["parts_before"]).intersection(parts):
                continue
            remaining = tuple(part for part in parts if part != move_part)
            if not nx.is_connected(planner.G_contact.subgraph(remaining)):
                continue

            current_precedence = precedence.subgraph(parts)
            for hold_part in remaining:
                if move_part in precedence.nodes[hold_part]["parts_after"]:
                    continue
                if (
                    not nx.has_path(precedence, hold_part, move_part)
                    and current_precedence.in_degree(move_part) > 0
                ):
                    continue

                for pair in grasps["grasp_id_pairs"].get((move_part, hold_part), []):
                    if not planner._check_grasp_pair_valid(
                        pair, parts, move_part, hold_part
                    ):
                        continue
                    suffix = search(remaining)
                    if suffix is not None:
                        return [(move_part, hold_part, pair)] + suffix
        return None

    result = search(tuple(planner.parts))
    print(f"states_explored={len(explored)}")
    if result is None:
        print("success=false")
        return

    print("success=true")
    print("disassembly:")
    for move_part, hold_part, pair in result:
        print(
            f"  move={move_part} hold={hold_part} "
            f"move_grasp={pair[0]} hold_grasp={pair[1]}"
        )
    print("assembly:")
    for move_part, hold_part, pair in reversed(result):
        print(
            f"  insert={move_part} hold={hold_part} "
            f"move_grasp={pair[0]} hold_grasp={pair[1]}"
        )


if __name__ == "__main__":
    main()
