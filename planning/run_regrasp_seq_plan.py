"""Plan a dual-arm sequence with explicit holder regrasp between operations.

The motion planner already executes holder grasp switches. The stock sequence
search nevertheless propagates one holder grasp through adjacent disassembly
steps, which can reject plans that merely require releasing and regrasping the
supported subassembly. This planner checks every operation with the original
precedence, connectivity, grasp-pair, IK, and collision data, then writes the
same optimized-chain contract consumed by fixture and motion planning.
"""

import argparse
import copy
import json
import os
import pickle
import sys
from time import time

import networkx as nx


project_base_dir = os.path.abspath(
    os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
)
sys.path.append(project_base_dir)

from planning.run_seq_opt import SequenceOptimizer
from planning.run_seq_plan import SequencePlanner


def find_regrasp_sequence(planner, precedence, grasp_cache):
    explored = set()

    def search(parts):
        parts = tuple(sorted(parts))
        if len(parts) == 1:
            return []
        if parts in explored:
            return None
        explored.add(parts)

        candidates = []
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

                valid_pairs = []
                for pair in grasp_cache["grasp_id_pairs"].get(
                    (move_part, hold_part), []
                ):
                    if planner._check_grasp_pair_valid(
                        pair, parts, move_part, hold_part
                    ):
                        valid_pairs.append(pair)
                if valid_pairs:
                    candidates.append(
                        (len(valid_pairs), move_part, hold_part, valid_pairs, remaining)
                    )

        # Try constrained steps first. This reduces backtracking and avoids
        # throwing away the rare full-PDZ orientation that made a pair possible.
        candidates.sort(key=lambda item: item[0])
        for _, move_part, hold_part, valid_pairs, remaining in candidates:
            suffix = search(remaining)
            if suffix is None:
                continue
            # The pair list is already deterministic for a fixed grasp cache.
            return [(move_part, hold_part, valid_pairs[0])] + suffix
        return None

    return search(tuple(planner.parts)), len(explored)


def validate_preferred_sequence(planner, precedence, grasp_cache, preferred):
    """Validate a fully specified disassembly sequence against current caches."""
    parts = tuple(sorted(planner.parts))
    sequence = []
    for step, item in enumerate(preferred):
        move_part = str(item["move"])
        hold_part = str(item["hold"])
        pair = (int(item["move_grasp"]), int(item["hold_grasp"]))
        if move_part not in parts or hold_part not in parts or move_part == hold_part:
            raise ValueError(f"invalid preferred parts at step {step}: {item}")
        if set(precedence.nodes[move_part]["parts_before"]).intersection(parts):
            raise ValueError(f"precedence blocks preferred step {step}: {item}")
        remaining = tuple(part for part in parts if part != move_part)
        if not nx.is_connected(planner.G_contact.subgraph(remaining)):
            raise ValueError(f"preferred step {step} disconnects remaining assembly")
        current_precedence = precedence.subgraph(parts)
        if move_part in precedence.nodes[hold_part]["parts_after"]:
            raise ValueError(f"preferred holder is blocked at step {step}: {item}")
        if (
            not nx.has_path(precedence, hold_part, move_part)
            and current_precedence.in_degree(move_part) > 0
        ):
            raise ValueError(f"preferred holder has no support path at step {step}: {item}")
        if pair not in grasp_cache["grasp_id_pairs"].get((move_part, hold_part), []):
            raise ValueError(f"preferred grasp pair absent at step {step}: {item}")
        if not planner._check_grasp_pair_valid(
            pair, parts, move_part, hold_part
        ):
            raise ValueError(f"preferred grasp pair invalid at step {step}: {item}")
        sequence.append((move_part, hold_part, pair))
        parts = remaining
    if len(parts) != 1:
        raise ValueError(
            f"preferred sequence leaves {len(parts)} parts; expected one supported base"
        )
    return sequence


def build_optimized_tree(parts, sequence):
    tree = nx.DiGraph()
    root = (tuple(sorted(parts)), None, None)
    tree.add_node(root)
    parent = root
    remaining = list(parts)
    for move_part, hold_part, (move_grasp_id, hold_grasp_id) in sequence:
        remaining.remove(move_part)
        child = (tuple(sorted(remaining)), hold_part, hold_grasp_id)
        tree.add_edge(
            parent,
            child,
            move_part=move_part,
            hold_part=hold_part,
            move_grasp_id=move_grasp_id,
            hold_grasp_id=hold_grasp_id,
        )
        parent = child
    return tree


def run_regrasp_seq_plan(assembly_dir, log_dir, preferred_sequence_path=None):
    t_start = time()
    with open(os.path.join(log_dir, "precedence.pkl"), "rb") as fp:
        precedence = pickle.load(fp)
    with open(os.path.join(log_dir, "grasps.pkl"), "rb") as fp:
        grasp_cache = pickle.load(fp)

    planner = SequencePlanner(
        os.path.join(project_base_dir, "assets"),
        assembly_dir,
        precedence,
        copy.deepcopy(grasp_cache),
        save_sdf=False,
        contact_eps=None,
    )
    if preferred_sequence_path is None:
        sequence, states_explored = find_regrasp_sequence(
            planner, precedence, grasp_cache
        )
    else:
        with open(preferred_sequence_path, "r") as fp:
            preferred = json.load(fp)["disassembly"]
        sequence = validate_preferred_sequence(
            planner, precedence, grasp_cache, preferred
        )
        states_explored = len(sequence)
    success = sequence is not None

    if success:
        tree = build_optimized_tree(planner.parts, sequence)
        # This also checks that the emitted artifact resolves every grasp id and
        # that every pair remains valid in its exact remaining-parts state.
        optimizer = SequenceOptimizer(precedence, grasp_cache)
        optimizer.get_sequence(tree)
        with open(os.path.join(log_dir, "tree_opt.pkl"), "wb") as fp:
            pickle.dump(tree, fp)

    stats_path = os.path.join(log_dir, "stats.json")
    with open(stats_path, "r") as fp:
        stats = json.load(fp)
    stats["regrasp_seq_plan"] = {
        "success": success,
        "time": round(time() - t_start, 2),
        "states_explored": states_explored,
    }
    with open(stats_path, "w") as fp:
        json.dump(stats, fp)

    print(f"success={str(success).lower()}")
    print(f"states_explored={states_explored}")
    if success:
        print("disassembly:")
        for move_part, hold_part, pair in sequence:
            print(
                f"  move={move_part} hold={hold_part} "
                f"move_grasp={pair[0]} hold_grasp={pair[1]}"
            )
        print("assembly:")
        for move_part, hold_part, pair in reversed(sequence):
            print(
                f"  insert={move_part} hold={hold_part} "
                f"move_grasp={pair[0]} hold_grasp={pair[1]}"
            )
    return success


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--assembly-dir", required=True)
    parser.add_argument("--log-dir", required=True)
    parser.add_argument("--preferred-sequence")
    args = parser.parse_args()
    if not run_regrasp_seq_plan(
        args.assembly_dir, args.log_dir, args.preferred_sequence
    ):
        raise SystemExit(1)
