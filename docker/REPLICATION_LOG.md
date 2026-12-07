---
venue: IROS
year: 2025
repo: Dingry__BunnyVisionPro
url: https://github.com/Dingry/BunnyVisionPro
commit: ea55fcc
paper: "Bunny-VisionPro: Real-Time Bimanual Dexterous Teleoperation for Imitation Learning"
languages: Python
ros: ROS 2 Humble (companion teleop server repo)
upstream_docker: none in this repo (companion bunny_teleop_server has docker/minimal/Dockerfile; not used, its server code is installed pinned in our image)
replication_files: CLAUDE.md, Dockerfile, docker/run_demo.sh, docker/run_retargeting.sh, docker/run_pipeline.sh, docker/fake_avp_server.py, docker/run_server_timed.py, docker/sapien_headless_client.py, docker/time_retargeting.py, docker/summarize.py
base_image: ros:humble
gpu_required: "no"
data: bundled (examples/retargeting/data/offline_avp_stream.pkl, 9 MB recorded Vision Pro stream)
demo: offline retargeting example (ability/allegro/svh) + full teleop pipeline (fake Vision Pro gRPC replay -> upstream detector node -> upstream teleop server -> headless SAPIEN client) with timing, joint-limit, contact and tracking checks
run_command: docker build -t osrr/dingry__bunnyvisionpro:demo . && docker run --rm --cpus=3 --network none -e ROS_DOMAIN_ID=340 -v $PWD/out:/out osrr/dingry__bunnyvisionpro:demo
result: partial
result_detail: "retargeting 3 hands x 450 frames OK (ability 1.68 ms/frame vs paper 3.43; server w/o loop joints 1.36 vs 2.54); pipeline 1428 cmds at 60 Hz, IK 1.02 ms (paper 0.74), IK pos err 0.10 mm, 0 joint-limit violations, finger self-contacts; coll./sing. avoidance and hardware not available"
fixes: sim_web_visualizer installed --no-deps (numpy<=1.23 pin) and its SAPIEN-2 package __init__ bypassed; upstream project_average_rotation bug (zero column when hand axis points up) fixed at run time; fake AVP gRPC server + held flat-hand calibration frame; SAPIEN robots built without visuals (no Vulkan); ROS_DOMAIN_ID 340 > DDS limit folded to 107 in an isolated --network none container; detector chmod +x
image_size: 3.3 GB
build_minutes: 6
work_minutes: 30
date: "2026-12-07"
---

## Summary

Bunny-VisionPro is a bimanual dexterous teleoperation system (Apple Vision Pro hand tracking ->
hand retargeting + arm IK -> 2x XArm7 + Ability hand), with haptic feedback and imitation learning on
top. This repo holds the ZMQ teleop client (`bunny_teleop`), examples and real-robot code; the
teleop **server** (ROS 2 Humble) is the companion repo `Dingry/bunny_teleop_server`.

Everything that can run without the headset/robots was run headless on CPU in one Docker image:

1. The offline retargeting tutorial (`examples/retargeting/retargeting.py`) on the bundled Vision
   Pro recording for the ability, allegro and svh hands (plus a vector-type ability run), with
   per-frame timing, keypoint residual and joint-limit checks.
2. The full teleop pipeline with the **unmodified** upstream server nodes: a fake Vision Pro gRPC
   server replays the recording with the Tracking Streamer protocol -> upstream
   `bimanual_hand_detector_node` -> upstream `run_robot_server` (dex_retargeting + pinocchio IK,
   with run-time timing probes) -> `TeleopClient` in a headless SAPIEN physics scene (the
   `examples/sapien` setup) checking joint limits, contacts and end-effector tracking.

Retargeting and IK timings are in the same range as Table 1 of the paper (faster for retargeting,
slightly slower for IK, on a busy host with 3 cores). The collision and singularity avoidance terms
of the arm controller (Table 1 rows "+Coll.", "+Sing.") are **not in the released code** (README
TODO), and the teleoperation success rates, user study, haptics and imitation learning need the
headset, robots and NN training. Result: `partial`.

## Repository

- `bunny_teleop/` client/server ZMQ protocol (`TeleopClient`, `TeleopServer`, `InitializationConfig`).
- `examples/minimal`, `examples/sapien` (Vulkan viewer client), `examples/retargeting` (offline
  retargeting + ray-traced rendering, needs `dex-urdf`), `examples/assets` URDFs.
- `real_control/` XArm7 + Ability hand drivers (hardware).
- Server repo (cloned in the image at 6dcde4a, May 2024): ROS 2 nodes `run_vision_server`
  (gRPC client of the headset app -> `BimanualHandDetection` topic) and `run_robot_server`
  (operator calibration, vector retargeting of the Ability hand, pinocchio damped-least-squares IK,
  60 Hz ZMQ command publisher, optional meshcat web visualizer).
- No tests, no Dockerfile in this repo.

## Steps

1. Read README/docs: the server lives in another repo; the docs point to `yzqin/bunny_teleop_server`
   (Docker Hub) or the server repo Dockerfile (`ros:humble`, legacy pip resolver, numpy 1.23).
   Paper (arXiv 2407.03162) Table 1: retargeting w/o loop joints 2.54 ms, loop joints as constraints
   34.98 ms, loop joints (ours) 3.43 ms, IK only 0.74 ms, +Coll 7.85, +Sing 10.42, +both 15.93 ms.
2. Wrote one `Dockerfile` (ros:humble) with era-pinned packages: torch 2.3.1 CPU, dex_retargeting
   0.4.1, pin 2.7.0, sapien 3.0.0b0, avp_stream 1.0, grpcio 1.64.1, numpy 1.26.4; server repo pinned
   at 6dcde4a with `hand_msgs` built by colcon; dex-urdf pinned to the last commit before 2024-09-18.
   - First build: `ResolutionImpossible ... sim-web-visualizer 0.6.0 depends on numpy<=1.23.0`.
     Fix: install sim_web_visualizer with `--no-deps` (+ meshcat 0.3.2).
3. Recording format: 1276 frames over 15.1 s, avp_stream `VisionProStreamer` dicts
   (wrist = YUP2ZUP @ raw, fingers raw, head = YUP2ZUP @ raw @ Rx(-90)). `docker/fake_avp_server.py`
   inverts those transforms and serves the frames over `handtracking.HandTrackingService` on port
   12345, so the upstream detector node runs unchanged against 127.0.0.1.
   The server only starts after 200 consecutive frames with flat, still hands; the recording has at
   most 23 such frames in a row, so the fake server first streams the flattest recorded frame
   (#12, mean finger bend 6.9 deg) 300 times at 90 Hz (+2 s), then replays with original timing.
4. Pipeline run errors and fixes:
   - Fast DDS: `Calculated port number is too high. Probably the domainId is over 232` with
     ROS_DOMAIN_ID=340. The container runs with `--network none` (+ ROS_LOCALHOST_ONLY=1) and
     `run_pipeline.sh` folds ids > 232 to `id % 233` = 107.
   - Server: `AttributeError: module 'sapien.core' has no attribute 'VisualRecord'`:
     sim_web_visualizer's package `__init__` imports its SAPIEN-2 client (we have SAPIEN 3 for the
     client). `run_server_timed.py` registers an empty package so only `base_visualizer_client` is
     loadable (the web visualizer is not enabled anyway).
   - Client: `vk::PhysicalDevice::createDeviceUnique: ErrorExtensionNotPresent` (lavapipe lacks the
     extensions SAPIEN needs; no GPU). The headless client uses a physics-only scene
     (`PhysxCpuSystem`), parses the URDFs and drops the visual records before building.
   - Server: `ValueError: Expected rotation matrix ... np.dot(R, R.T) gives ... [0, 0, 0]` in
     `project_average_rotation` (utils/robot_utils.py): the gravity-aligned column is
     `gravity_dir * same_direction`, all zeros when that hand axis points up. In the recording the
     hands are upright (fingers up), so it is hit. Patched at run time (`-gravity_dir` in that
     case), upstream files untouched; `BUNNY_FIX_GRAVITY_PROJECTION=0` disables the patch.
   - `PhysxArticulation` has no `set_drive_target` in SAPIEN 3 -> set per joint.
5. Joint-limit checks: dex_retargeting's SLSQP returns optimized joints up to 1.0e-3 rad outside
   the URDF limits (solver tolerance), so violations are counted above 2 mrad. For svh the *derived*
   mimic joints go up to 0.96 rad outside their URDF limits (mimic multiplier/offset vs. limits in
   dex-urdf); reported separately, not in the PASS criterion.
6. Full demo `docker run` (default CMD) took ~50 s; PASS.

## Result

Host load (uptime) during the final run: 7.2-7.7 (16 cores, other replications running);
container limited to `--cpus=3`, OMP/BLAS threads 3.

```
[timing] DexPilotOptimizer mimic-adaptor=True qpos-dim=10 opt-dim=6: 900 retarget calls, mean 1.94 ms, median 1.68 ms, p95 3.69 ms; keypoint residual mean 26.5 mm; joint-limit violations (>2 mrad) 0, ...
[demo] ability  DexPilotOptimizer ... time ms mean 1.94 / median 1.68 / p95 3.69 (n=900); keypoint residual mm mean 26.46 ...
[demo] allegro  DexPilotOptimizer qpos-dim 16 ... time ms mean 3.67 / median 3.13 / p95 7.84 (n=900); keypoint residual mm mean 38.92 ...
[demo] svh      DexPilotOptimizer qpos-dim 20 opt-dim 9 ... time ms mean 2.32 / median 2.03 ...; limit violations (>2 mrad) 0 (...; derived mimic joints: max excess 0.9625 rad)
[demo] ability_vector VectorOptimizer ... time ms mean 1.66 / median 1.46 / p95 3.54 (n=900); keypoint residual mm mean 24.35 / median 20.86 ...
[demo] ===== teleop pipeline (fake AVP -> detector -> server -> SAPIEN client) =====
[demo] server retargeting (vector, ability, no loop joints) ms: mean 2.40 / median 1.36 / p95 6.88 (n=3224)
[demo] server retargeting keypoint residual mm: left mean 13.04 / median 11.62 / p95 26.77 (n=1612); right mean 16.74 / median 17.38 / p95 25.46 (n=1612)
[demo] server IK step (pinocchio DLS, 1 call per 1/60 s timer) ms: mean 1.30 / median 1.02 / p95 3.44 (n=2856)
[demo] server IK residual: pos mm mean 0.12 / median 0.10 / p95 0.27 (n=2856); rot deg mean 0.06 / median 0.06 / p95 0.06 (n=2856)
[demo] server published 1428 commands (60.0 Hz)
[demo] client: 1417 sim steps, 966 distinct commands in 29.1 s; joint-limit violations (>2 mrad) 0 (max excess 0.0010 rad)
[demo] client contacts (penetration > 1 mm, step-count): {'robot_robot': 0, 'self_': 2207, 'robot_table': 0}
[demo]      416  (0, 'index_L2') - (0, 'thumb_L2')
[demo]      409  (1, 'ring_L2') - (1, 'thumb_L2')
[demo] client ee tracking (SAPIEN FK of commanded arm qpos vs server target ee pose): pos mm mean 0.14 / median 0.10 / p95 0.30 (n=2834); rot deg ... median 0.06
[demo] ===== comparison with paper Table 1 (i7-12700KF, ms per call) =====
[demo] Retargeting (w/o loop joints)    paper   2.54  here   1.36   (server, vector, ability retargeting URDF (10 independent joints))
[demo] Retargeting (loop joints ours)   paper   3.43  here   1.68   (example, dexpilot, dex-urdf ability hand with mimic joints)
[demo] Retargeting (loop joints ours)   paper   3.43  here   1.46   (example script with vector type, dex-urdf ability hand with mimic joints)
[demo] Motion Control (IK only)         paper   0.74  here   1.02   (server, pinocchio IK, 100 iter max per call)
[demo] Motion Control + Coll. / + Sing. / + both (7.85 / 10.42 / 15.93 ms): not in the released code (README TODO)
[demo] RESULT: PASS
```

Comparison with the paper:

| Table 1 module | paper (i7-12700KF) | here (median, 3 CPUs, load ~7.5) |
|---|---|---|
| Retargeting w/o loop joints | 2.54 ms | 1.36 ms (server, vector, Ability 10 independent joints) |
| Retargeting loop joints as constraints | 34.98 ms | not available (no code) |
| Retargeting loop joints (ours) | 3.43 ms | 1.68 ms dexpilot / 1.46 ms vector (Ability with mimic joints, 6 optimized DoF) |
| Motion control IK only | 0.74 ms | 1.02 ms (mean 1.30, p95 3.44) |
| + Coll. / + Sing. / + both | 7.85 / 10.42 / 15.93 ms | not in released code |
| Haptic PWM | 0.04 ms | hardware |

- Claim "> 60 Hz real time": the server published at 60.0 Hz (its timer rate) with per-detection
  retargeting of both hands plus two IK calls per 1/60 s fitting easily on 3 cores.
- Claim "loop-joint retargeting at a speed comparable to retargeting without loop joints": holds
  (1.46-1.68 ms vs 1.36 ms). The 10x slower constrained variant cannot be checked.
- Safety: no joint-limit violations above solver tolerance in any command; no robot-robot or
  robot-table contacts in this recording; finger self-contacts (thumb vs. other fingers, ~2200
  contact-steps) occur, as expected since the released server has no collision handling.
- Tracking: robot-vs-human keypoint-vector residual 11.6-17.4 mm median (server, vector
  wrist-to-fingertip vectors); arm IK reaches the filtered wrist target within 0.1 mm / 0.06 deg.
  The paper reports no tracking-error numbers to compare with.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/Dingry__BunnyVisionPro.git
cd Dingry__BunnyVisionPro
docker build --progress=plain -t osrr/dingry__bunnyvisionpro:demo .
mkdir -p out
docker run --rm --cpus=3 --network none -e ROS_DOMAIN_ID=340 -v $PWD/out:/out osrr/dingry__bunnyvisionpro:demo
# single parts:
docker run --rm --cpus=3 -v $PWD/out:/out osrr/dingry__bunnyvisionpro:demo bash docker/run_retargeting.sh
docker run --rm --cpus=3 --network none -v $PWD/out:/out osrr/dingry__bunnyvisionpro:demo bash docker/run_pipeline.sh
```

Outputs in `out/`: retargeted trajectories (`ability.pkl`, `allegro.pkl`, `svh.pkl`,
`ability_vector.pkl`), `*_stats.json`, `server_stats.json`, `client_stats.json`, and the logs of
the four pipeline processes. Data is bundled in the repo; network access is needed only for the build.

## Limitations / notes

- Hardware-only (not attempted): live Vision Pro tracking, the real XArm7 + Ability hand
  (`real_control/`), haptic feedback device, teleoperation success rates (Tables 2-4), user study,
  and imitation-learning policies (NN training, out of scope).
- Collision and singularity avoidance (paper Eq. 4-6, Table 1 rows) are not in the released server
  (README TODO list); the server does plain damped-least-squares IK.
- The operator calibration uses a held frame of the recording (the recording itself never holds a
  flat-hand pose for 200 frames); with the recorded upright hands the upstream gravity projection
  crashes, so it was patched at run time (upstream bug for hand axes pointing up).
- `render_retargeting.py` (ray-traced videos) and the SAPIEN viewer need a Vulkan GPU (the host GPU
  was down; lavapipe lacks SAPIEN's required extensions): not run. The SAPIEN client is physics-only.
- The fake server uses avp_stream 1.0's protocol (the Tracking Streamer version of 2024); the end of
  the stream makes the upstream detector exit with `AttributeError: ... no attribute 'stream_thread'`
  (upstream `close()` bug, harmless at shutdown).
- ROS_DOMAIN_ID 340 exceeds the DDS limit (232); the pipeline is isolated with `--network none` and
  uses 107 inside the container.
- Timings were measured on a shared host (load ~7.5 on 16 cores) with a 3-CPU cap, so they are
  indicative only. The CPU is not the paper's i7-12700KF.
