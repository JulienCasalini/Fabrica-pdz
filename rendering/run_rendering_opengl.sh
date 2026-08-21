#!/bin/bash

HEADLESS=false
PAUSE_AT_START=false
POSITIONAL=()
for arg in "$@"; do
    if [ "$arg" == "--headless" ] || [ "$arg" == "headless" ]; then
        HEADLESS=true
    elif [ "$arg" == "--paused" ] || [ "$arg" == "--pause-at-start" ]; then
        PAUSE_AT_START=true
    else
        POSITIONAL+=("$arg")
    fi
done

EXP_NAME=${POSITIONAL[0]}
ASSEMBLY=${POSITIONAL[1]}
ASSEMBLY_DIR=${POSITIONAL[2]:-fabrica}
RENDER_FRAME_STRIDE=${RENDER_FRAME_STRIDE:-1}

if [ "$PAUSE_AT_START" == true ] && [ "$HEADLESS" == true ]; then
    echo "Paused interactive rendering cannot be combined with --headless." >&2
    exit 2
elif [ "$PAUSE_AT_START" == true ]; then
    python rendering/render_motion_plan.py --assembly-dir assets/$ASSEMBLY_DIR/$ASSEMBLY --log-dir logs/$EXP_NAME/$ASSEMBLY --frame-stride "$RENDER_FRAME_STRIDE" --pause-at-start
elif [ "$HEADLESS" == true ]; then
    xvfb-run -a -s "-screen 0 1920x1080x24" python rendering/render_motion_plan.py --assembly-dir assets/$ASSEMBLY_DIR/$ASSEMBLY --log-dir logs/$EXP_NAME/$ASSEMBLY --record-path records/opengl/$EXP_NAME/${ASSEMBLY}.mp4 --frame-stride "$RENDER_FRAME_STRIDE"
else
    python rendering/render_motion_plan.py --assembly-dir assets/$ASSEMBLY_DIR/$ASSEMBLY --log-dir logs/$EXP_NAME/$ASSEMBLY --record-path records/opengl/$EXP_NAME/${ASSEMBLY}.mp4 --frame-stride "$RENDER_FRAME_STRIDE"
fi
