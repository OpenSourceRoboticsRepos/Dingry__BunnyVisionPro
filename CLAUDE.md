# CLAUDE.md

## What this is

Bunny-VisionPro (IROS 2025): bimanual dexterous teleoperation with an Apple Vision Pro. This repo
holds the light-weight **client** package `bunny_teleop` (ZMQ client/server protocol and
initialization config), examples and real-robot control code. The **teleop server** (ROS 2 Humble
nodes: Vision Pro hand detector, hand retargeting with `dex_retargeting`, pinocchio arm IK, web
visualizer) lives in a separate repo, https://github.com/Dingry/bunny_teleop_server.

## Layout

- `bunny_teleop/bimanual_teleop_client.py` - `TeleopClient`: sends `InitializationConfig` (REQ on port+1),
  then receives `target_qpos`/`ee_pose` commands (SUB on port, default 5500).
- `bunny_teleop/bimanual_teleop_server.py` - `TeleopServer`, the ZMQ side used by the server repo.
- `bunny_teleop/init_config.py` - `InitializationConfig`, `BimanualAlignmentMode`.
- `examples/minimal/minimal.py` - prints received commands (17-DoF XArm7 + Ability hand per side).
- `examples/sapien/sapien_teleop_example.py` - SAPIEN viewer client (needs Vulkan display).
- `examples/retargeting/` - offline retargeting of the bundled recording `data/offline_avp_stream.pkl`
  (1276 frames, 15 s) to ability/allegro/svh hands (`retargeting.py`), and ray-traced video
  rendering (`render_retargeting.py`, needs a CUDA/Vulkan GPU). Needs `dex-urdf` cloned next to it.
- `examples/assets/` - URDFs/meshes (XArm7, Ability hand, assemblies).
- `real_control/` - real XArm7 + Ability hand control (hardware only).

## Build / run

Upstream: `pip install -e .` (client) and `pip install dex_retargeting tyro sapien opencv-python` for the
examples; server via the `yzqin/bunny_teleop_server` image or its `docker/minimal/Dockerfile`.
Server commands: `run_vision_server -c visionpro_config.yml` and
`run_robot_server -c visionpro_config.yml -k bimanual_xarm7_ability.yml [-comm sim_web_visualizer.yml]`.
The server waits for the client's init config, then for ~200 detections with both hands flat and still
(operator calibration) before it publishes commands at 60 Hz.

## Docker (replication)

`Dockerfile` (root, added for the replication; FROM ros:humble, CPU-only) installs this repo, the
server repo pinned at 6dcde4a (hand_msgs built with colcon), dex_retargeting 0.4.1, pin 2.7.0,
SAPIEN 3.0.0b0, avp_stream 1.0 and dex-urdf.

    docker build --progress=plain -t osrr/dingry__bunnyvisionpro:demo .
    docker run --rm --cpus=3 -e ROS_DOMAIN_ID=340 -v $PWD/out:/out osrr/dingry__bunnyvisionpro:demo

`docker/run_demo.sh` (default CMD) runs:
1. `docker/run_retargeting.sh` - the retargeting example for ability/allegro/svh, timed per frame by
   `docker/time_retargeting.py` (wraps `SeqRetargeting.retarget`).
2. `docker/run_pipeline.sh` - `docker/fake_avp_server.py` (gRPC server replaying the recording with the
   Tracking Streamer protocol, preceded by a held flat-hand calibration frame) -> upstream detector node
   -> upstream robot server via `docker/run_server_timed.py` (timing/residual probes) ->
   `docker/sapien_headless_client.py` (headless version of the SAPIEN example: joint limits, contacts,
   ee tracking).
3. `docker/summarize.py` - metrics vs. paper Table 1 and `[demo] RESULT: PASS|FAIL`.

Hardware-only parts (headset, haptics, XArm7/Ability hand, policy learning) are not exercised.
