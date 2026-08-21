#!/bin/bash

EXP_NAME=$1
ASSEMBLY=$2
SETUP=${3:-panda}
ASSEMBLY_DIR=${4:-fabrica}

ARM=""
GRIPPER=""
FT_SENSOR=""
MAX_N_GRASP=100

if [ "$SETUP" == "panda" ]; then
  ARM="panda"
  GRIPPER="panda"
  FT_SENSOR="none"
elif [ "$SETUP" == "panda-robotiq" ]; then
  ARM="panda"
  GRIPPER="robotiq-140"
  FT_SENSOR="none"
elif [ "$SETUP" == "xarm7" ]; then
  ARM="xarm7"
  GRIPPER="robotiq-140"
  FT_SENSOR="move"
elif [ "$SETUP" == "ur5e" ]; then
  ARM="ur5e"
  GRIPPER="robotiq-85"
  FT_SENSOR="none"
elif [ "$SETUP" == "kuka" ]; then
  ARM="kuka"
  GRIPPER="robotiq-140"
  FT_SENSOR="none"
elif [ "$SETUP" == "kuka-pdz" ] || [ "$SETUP" == "kuka-pdz-8" ]; then
  ARM="kuka"
  GRIPPER="pdz"
  FT_SENSOR="none"
  MAX_N_GRASP=250
elif [ "$SETUP" == "kuka-pdz-14" ]; then
  ARM="kuka"
  GRIPPER="pdz-14"
  FT_SENSOR="none"
  MAX_N_GRASP=250
else
  echo "Error: Unsupported SETUP value '$SETUP'. Please use 'panda', 'xarm7', 'ur5e', 'kuka', 'kuka-pdz-8', or 'kuka-pdz-14'."
  exit 1
fi

export OMP_NUM_THREADS=1

echo "Running precedence and path planning..."
python planning/run_preced_plan.py --assembly-dir assets/$ASSEMBLY_DIR/$ASSEMBLY --log-dir logs/$EXP_NAME/$ASSEMBLY --num-proc 12 --arm $ARM

echo "Running grasp and arm IK generation..."
python planning/run_grasp_arm_gen.py --assembly-dir assets/$ASSEMBLY_DIR/$ASSEMBLY --log-dir logs/$EXP_NAME/$ASSEMBLY --num-proc 50 --max-n-grasp $MAX_N_GRASP --arm $ARM --gripper $GRIPPER --ft-sensor $FT_SENSOR

echo "Running sequence planning..."
if [[ "$GRIPPER" == pdz* ]]; then
  if [ -n "${PREFERRED_SEQUENCE:-}" ]; then
    python planning/run_regrasp_seq_plan.py --assembly-dir assets/$ASSEMBLY_DIR/$ASSEMBLY --log-dir logs/$EXP_NAME/$ASSEMBLY --preferred-sequence "$PREFERRED_SEQUENCE"
  else
    python planning/run_regrasp_seq_plan.py --assembly-dir assets/$ASSEMBLY_DIR/$ASSEMBLY --log-dir logs/$EXP_NAME/$ASSEMBLY
  fi
else
  python planning/run_seq_plan.py --assembly-dir assets/$ASSEMBLY_DIR/$ASSEMBLY --log-dir logs/$EXP_NAME/$ASSEMBLY --plot

  echo "Running sequence optimization..."
  python planning/run_seq_opt.py --log-dir logs/$EXP_NAME/$ASSEMBLY --plot
fi

echo "Running fixture generation..."
python planning/run_fixture_gen.py --assembly-dir assets/$ASSEMBLY_DIR/$ASSEMBLY --log-dir logs/$EXP_NAME/$ASSEMBLY --optimized

echo "Running complete motion planning..."
if [[ "$GRIPPER" == pdz* ]]; then
  python planning/run_motion_plan_reliable.py --assembly-dir assets/$ASSEMBLY_DIR/$ASSEMBLY --log-dir logs/$EXP_NAME/$ASSEMBLY --optimized --seeds "${MOTION_SEEDS:-0,1,2,3,4}"
else
  python planning/run_motion_plan.py --assembly-dir assets/$ASSEMBLY_DIR/$ASSEMBLY --log-dir logs/$EXP_NAME/$ASSEMBLY --optimized
fi

echo "Done."
