#!/bin/bash
# Full teleoperation pipeline without the headset:
#   fake_avp_server.py (replays the recorded Vision Pro stream over gRPC)
#   -> bimanual_hand_detector_node.py (upstream ROS 2 node, via run_vision_server)
#   -> run_robot_server (upstream ROS 2 teleop server: retargeting + pinocchio IK, timing probes)
#   -> sapien_headless_client.py (TeleopClient + SAPIEN physics, safety/tracking checks)
OUT=${OUT:-/out}; mkdir -p $OUT
source /opt/ros/humble/setup.bash
source /ws/bunny_teleop_server/ros/install/local_setup.bash
# Fast DDS only accepts domain ids <= 232 (UDP port = 7400 + 250*id). The pipeline is meant to run in a
# container started with --network none, so ROS traffic cannot leave it anyway; larger ids are folded.
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-340}
if [ "$ROS_DOMAIN_ID" -gt 232 ]; then
  echo "[pipeline] ROS_DOMAIN_ID=$ROS_DOMAIN_ID is above the DDS limit (232); using $((ROS_DOMAIN_ID % 233))"
  export ROS_DOMAIN_ID=$((ROS_DOMAIN_ID % 233))
fi
export ROS_LOCALHOST_ONLY=1
SRV=/ws/bunny_teleop_server
cat > /tmp/avp_local.yml <<YML
cameras:
  - visionpro:
      type: visionpro
      avp_ip: "127.0.0.1"
YML
export BUNNY_SERVER_STATS=$OUT/server_stats.json
python3 /ws/BunnyVisionPro/docker/run_server_timed.py -c /tmp/avp_local.yml \
    -k $SRV/configs/kinematics_config/bimanual_xarm7_ability.yml > $OUT/server.log 2>&1 &
SERVER_PID=$!
sleep 4
python3 /ws/BunnyVisionPro/docker/sapien_headless_client.py --out $OUT/client_stats.json > $OUT/client.log 2>&1 &
CLIENT_PID=$!
sleep 2
python3 /ws/BunnyVisionPro/docker/fake_avp_server.py --log $OUT/avp_sent.json > $OUT/fake_avp.log 2>&1 &
AVP_PID=$!
sleep 1
run_vision_server -c /tmp/avp_local.yml > $OUT/detector.log 2>&1 &
DET_PID=$!
wait $CLIENT_PID
kill -TERM $SERVER_PID 2>/dev/null; sleep 1
kill $AVP_PID $DET_PID 2>/dev/null; pkill -f bimanual_hand_detector_node 2>/dev/null
wait 2>/dev/null
for f in fake_avp detector server client; do echo "----- $f.log (tail)"; grep -v "^\s*$" $OUT/$f.log | tail -8; done
