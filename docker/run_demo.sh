#!/bin/bash
# Default demo: offline retargeting example + full headless teleop pipeline, then a summary/verdict.
export OUT=${OUT:-/out}; mkdir -p $OUT
echo "[demo] step 1/2: offline retargeting example (examples/retargeting)"
bash /ws/BunnyVisionPro/docker/run_retargeting.sh
echo "[demo] step 2/2: teleop pipeline: fake Vision Pro -> detector -> teleop server -> headless SAPIEN client"
bash /ws/BunnyVisionPro/docker/run_pipeline.sh
python3 /ws/BunnyVisionPro/docker/summarize.py $OUT
