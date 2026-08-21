"""Initialize a fresh KUKA/PDZ8 run from the reviewed precedence artifacts.

Precedence planning uses the RedMax contact simulation and is the least
portable stage of the pipeline.  The default reproduction path reuses only its
small graph/contact output, then independently reruns grasp retargeting,
sequence selection, fixture generation, motion planning, and dense validation.
Set REGENERATE_PRECEDENCE=1 in the shell driver to recompute this stage too.
"""

import argparse
import json
import os
import shutil


REFERENCE_FILES = ("precedence.pkl", "contact.pkl")


def prepare(reference_dir, output_dir):
    if os.path.abspath(reference_dir) == os.path.abspath(output_dir):
        raise ValueError("reference and output directories must be different")

    existing = os.path.isdir(output_dir) and os.listdir(output_dir)
    if existing:
        raise FileExistsError(
            f"{output_dir} is not empty; choose a new experiment name"
        )

    os.makedirs(output_dir, exist_ok=True)
    for name in REFERENCE_FILES:
        source = os.path.join(reference_dir, name)
        if not os.path.isfile(source):
            raise FileNotFoundError(source)
        shutil.copy2(source, os.path.join(output_dir, name))

    stats = {
        "preced_plan": {
            "time": 0.0,
            "reused_reviewed_artifact": os.path.normpath(reference_dir),
        }
    }
    with open(os.path.join(output_dir, "stats.json"), "w") as fp:
        json.dump(stats, fp, indent=2)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--reference-dir", required=True)
    parser.add_argument("--output-dir", required=True)
    args = parser.parse_args()
    prepare(args.reference_dir, args.output_dir)


if __name__ == "__main__":
    main()
