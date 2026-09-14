#!/bin/bash
#
# Replay one motion plan in Blender (high quality, slow; records an MP4).
#
# Usage:
#   run_rendering_blender.sh <log-root> <assembly> [<assembly-subdir>] [options]
#
# Positional:
#   log-root         directory under logs/           (e.g. kuka_pdz8_cm_aruco)
#   assembly         assembly name under assets/<assembly-subdir>/ (e.g. plumbers_block)
#   assembly-subdir  optional, default 'fabrica'  -> assets/<assembly-subdir>/<assembly>
#
# By default the plan dir is  logs/<log-root>/<assembly>  -- i.e. the run-dir
# basename has to equal the assembly name. Override that with either:
#
#   --run NAME           run-dir basename under logs/<log-root>/  (default: <assembly>)
#                        -> logs/<log-root>/<NAME>
#   --log-dir PATH       fully explicit plan dir (wins over --run / positionals)
#
# Other options:
#   --assembly-dir PATH  fully explicit assembly dir (wins over assets/<subdir>/<assembly>)
#   --record-path PATH   MP4 output path (default: records/blender/<log-root>/<run>.mp4);
#                        ignored in --paused mode
#   --frame-stride N     forwarded to the OpenGL pre-pass (or export RENDER_FRAME_STRIDE)
#   --paused             open the interactive OpenGL viewer paused on frame 0 and skip
#                        the Blender render (Space play/pause, S/F slower/faster);
#                        not with --headless
#   --headless           render through an auto-selected Xvfb display
#
# Every run first replays the plan with rendering/render_motion_plan.py (this
# refreshes the held-part cache traj.npy) and then, unless --paused, renders the
# Blender MP4 with rendering/render_traj_blender.py.
#
# Examples:
#   run_rendering_blender.sh kuka_pdz8_cm_aruco plumbers_block
#   run_rendering_blender.sh kuka_pdz8_cm_aruco plumbers_block --run plumbers_block_new_3 --paused
#   run_rendering_blender.sh kuka_pdz8_cm_aruco cooling_manifold --log-dir logs/scratch/cm_try7

set -eu

HEADLESS=false
PAUSE_AT_START=false
RUN=""
LOG_DIR=""
ASSEMBLY_DIR_OVERRIDE=""
RECORD_PATH=""
FRAME_STRIDE="${RENDER_FRAME_STRIDE:-1}"
POSITIONAL=()

usage() {
    sed -n '2,37p' "$0" | sed 's/^#\{0,1\} \{0,1\}//'
}

while [ $# -gt 0 ]; do
    case "$1" in
        --headless|headless)         HEADLESS=true; shift ;;
        --paused|--pause-at-start)   PAUSE_AT_START=true; shift ;;
        --run)                       RUN="$2"; shift 2 ;;
        --run=*)                     RUN="${1#*=}"; shift ;;
        --log-dir)                   LOG_DIR="$2"; shift 2 ;;
        --log-dir=*)                 LOG_DIR="${1#*=}"; shift ;;
        --assembly-dir)              ASSEMBLY_DIR_OVERRIDE="$2"; shift 2 ;;
        --assembly-dir=*)            ASSEMBLY_DIR_OVERRIDE="${1#*=}"; shift ;;
        --record-path)               RECORD_PATH="$2"; shift 2 ;;
        --record-path=*)             RECORD_PATH="${1#*=}"; shift ;;
        --frame-stride)              FRAME_STRIDE="$2"; shift 2 ;;
        --frame-stride=*)            FRAME_STRIDE="${1#*=}"; shift ;;
        -h|--help)                   usage; exit 0 ;;
        --*)                         echo "unknown option: $1" >&2; usage >&2; exit 2 ;;
        *)                           POSITIONAL+=("$1"); shift ;;
    esac
done

EXP_NAME="${POSITIONAL[0]:-}"
ASSEMBLY="${POSITIONAL[1]:-}"
ASSEMBLY_SUBDIR="${POSITIONAL[2]:-fabrica}"

if [ -z "$EXP_NAME" ] || [ -z "$ASSEMBLY" ]; then
    echo "error: <log-root> and <assembly> are required" >&2
    usage >&2
    exit 2
fi

RUN="${RUN:-$ASSEMBLY}"
[ -n "$LOG_DIR" ]      || LOG_DIR="logs/$EXP_NAME/$RUN"
ASSEMBLY_DIR="${ASSEMBLY_DIR_OVERRIDE:-assets/$ASSEMBLY_SUBDIR/$ASSEMBLY}"
[ -n "$RECORD_PATH" ] || RECORD_PATH="records/blender/$EXP_NAME/$(basename "$LOG_DIR").mp4"

if [ ! -d "$LOG_DIR" ]; then
    echo "error: plan dir not found: $LOG_DIR" >&2
    exit 2
fi
if [ ! -d "$ASSEMBLY_DIR" ]; then
    echo "error: assembly dir not found: $ASSEMBLY_DIR" >&2
    exit 2
fi

COMMON=(--assembly-dir "$ASSEMBLY_DIR" --log-dir "$LOG_DIR")

if [ "$PAUSE_AT_START" == true ] && [ "$HEADLESS" == true ]; then
    echo "Paused interactive rendering cannot be combined with --headless." >&2
    exit 2
elif [ "$PAUSE_AT_START" == true ]; then
    python rendering/render_motion_plan.py "${COMMON[@]}" --frame-stride "$FRAME_STRIDE" --pause-at-start
elif [ "$HEADLESS" == true ]; then
    xvfb-run -a -s "-screen 0 1920x1080x24" python rendering/render_motion_plan.py "${COMMON[@]}" --frame-stride "$FRAME_STRIDE"
    xvfb-run -a -s "-screen 0 1920x1080x24" python rendering/render_traj_blender.py "${COMMON[@]}" --record-path "$RECORD_PATH" --verbose
else
    python rendering/render_motion_plan.py "${COMMON[@]}" --frame-stride "$FRAME_STRIDE"
    python rendering/render_traj_blender.py "${COMMON[@]}" --record-path "$RECORD_PATH" --verbose
fi
