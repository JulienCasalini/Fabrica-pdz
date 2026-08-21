#!/bin/bash
set -euo pipefail

EXP_NAME=${1:-kuka_pdz8_reproduced}
NUM_PROC=${NUM_PROC:-30}
PRECEDENCE_NUM_PROC=${PRECEDENCE_NUM_PROC:-12}
MOTION_SEEDS=${MOTION_SEEDS:-0,1,2,3,4}
REGENERATE_PRECEDENCE=${REGENERATE_PRECEDENCE:-0}
REFERENCE_PLAN=${REFERENCE_PLAN:-logs/kuka_pdz8_table111x115}
SOURCE_GRASP_ROOT=${SOURCE_GRASP_ROOT:-planning/reference_grasps/kuka_pdz14}

for ASSEMBLY in plumbers_block cooling_manifold; do
  ASSEMBLY_DIR="assets/fabrica/$ASSEMBLY"
  LOG_DIR="logs/$EXP_NAME/$ASSEMBLY"
  SOURCE_CACHE="$SOURCE_GRASP_ROOT/$ASSEMBLY/grasps.pkl"

  if [ "$REGENERATE_PRECEDENCE" = "1" ]; then
    mkdir -p "$LOG_DIR"
    python planning/run_preced_plan.py \
      --assembly-dir "$ASSEMBLY_DIR" --log-dir "$LOG_DIR" \
      --num-proc "$PRECEDENCE_NUM_PROC" --arm kuka
  else
    python planning/prepare_kuka_pdz8_reproduction.py \
      --reference-dir "$REFERENCE_PLAN/$ASSEMBLY" \
      --output-dir "$LOG_DIR"
  fi

  python planning/retarget_pdz_grasp_cache.py \
    --assembly-dir "$ASSEMBLY_DIR" \
    --precedence "$LOG_DIR/precedence.pkl" \
    --source-cache "$SOURCE_CACHE" \
    --output-cache "$LOG_DIR/grasps.pkl" \
    --target-gripper pdz --num-proc "$NUM_PROC"

  if [ "$ASSEMBLY" = "cooling_manifold" ]; then
    python planning/run_regrasp_seq_plan.py \
      --assembly-dir "$ASSEMBLY_DIR" --log-dir "$LOG_DIR" \
      --preferred-sequence planning/configs/kuka_pdz8_cooling_manifold_sequence.json
  else
    python planning/run_regrasp_seq_plan.py \
      --assembly-dir "$ASSEMBLY_DIR" --log-dir "$LOG_DIR"
  fi

  python planning/run_fixture_gen.py \
    --assembly-dir "$ASSEMBLY_DIR" --log-dir "$LOG_DIR" --optimized

  python planning/run_motion_plan_reliable.py \
    --assembly-dir "$ASSEMBLY_DIR" --log-dir "$LOG_DIR" \
    --optimized --seeds "$MOTION_SEEDS"
done

echo "Validated KUKA + full PDZ 8 mm plans written to logs/$EXP_NAME"
