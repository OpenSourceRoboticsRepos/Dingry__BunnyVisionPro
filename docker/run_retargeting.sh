#!/bin/bash
# Offline retargeting example (examples/retargeting, docs/example/retargeting.md) on the bundled
# Vision Pro recording, for the three hands of the tutorial, with per-frame timing.
set -e
OUT=${OUT:-/out}; mkdir -p $OUT
cd /ws/BunnyVisionPro/examples/retargeting
for robot in ${ROBOTS:-ability allegro svh}; do
  echo "[retarget] === $robot (dexpilot, as in the tutorial) ==="
  python3 /ws/BunnyVisionPro/docker/time_retargeting.py --stats $OUT/retarget_${robot}_stats.json -- \
      --robot-name $robot --data-path data/offline_avp_stream.pkl --output-path $OUT/${robot}.pkl 2>&1 | grep -v "it/s\]$" | tail -3
  python3 -c "
import pickle,numpy as np; d=pickle.load(open('$OUT/${robot}.pkl','rb'))
print('[retarget] $robot output:', {k:v.shape for k,v in d['data'].items()}, 'dofs', d['meta_data']['dofs'])"
done
echo "[retarget] === ability, vector retargeting (same objective type as the teleop server, but with mimic joints) ==="
RETARGET_TYPE=vector python3 /ws/BunnyVisionPro/docker/time_retargeting.py --stats $OUT/retarget_ability_vector_stats.json -- \
    --robot-name ability --data-path data/offline_avp_stream.pkl --output-path $OUT/ability_vector.pkl 2>&1 | grep -v "it/s\]$" | tail -2
