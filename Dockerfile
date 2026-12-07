# Bunny-VisionPro (IROS 2025) -- offline, headless, CPU-only replication image.
#
# Contains: this repo (bunny_teleop client + examples), the companion teleop server
# (github.com/Dingry/bunny_teleop_server @ 6dcde4a, ROS 2 Humble, pinocchio IK + dex_retargeting),
# dex_retargeting 0.4.1, dex-urdf hand models and SAPIEN 3.0.0b0 (physics only, no Vulkan needed).
# The Apple Vision Pro is replaced by docker/fake_avp_server.py, a gRPC server that replays the
# recorded stream examples/retargeting/data/offline_avp_stream.pkl with the Tracking Streamer protocol.
#
# Build:   docker build --progress=plain -t osrr/dingry__bunnyvisionpro:demo .
# Run:     docker run --rm --cpus=3 -e ROS_DOMAIN_ID=340 --name osrr_bunny osrr/dingry__bunnyvisionpro:demo
#          (= docker/run_demo.sh: offline retargeting example for ability/allegro/svh + full pipeline
#           fake AVP -> detector node -> teleop server -> headless SAPIEN client; prints [demo] RESULT)
# Outputs: add -v $PWD/out:/out to keep the retargeting pickles and metrics JSON.
# Single steps:
#          docker run --rm --cpus=3 osrr/dingry__bunnyvisionpro:demo bash /ws/BunnyVisionPro/docker/run_retargeting.sh
#          docker run --rm --cpus=3 -e ROS_DOMAIN_ID=340 osrr/dingry__bunnyvisionpro:demo bash /ws/BunnyVisionPro/docker/run_pipeline.sh
FROM ros:humble

ENV DEBIAN_FRONTEND=noninteractive LANG=C.UTF-8 LC_ALL=C.UTF-8 PIP_NO_CACHE_DIR=1 \
    OMP_NUM_THREADS=3 OPENBLAS_NUM_THREADS=3 MKL_NUM_THREADS=3 NUMEXPR_NUM_THREADS=3

RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-pip python3-dev git curl procps \
        libvulkan1 mesa-vulkan-drivers libgl1 libglib2.0-0 \
    && rm -rf /var/lib/apt/lists/*

# Versions of the code's era (server commit May 2024, client repo Sep 2024).
RUN pip install torch==2.3.1 --index-url https://download.pytorch.org/whl/cpu && \
    pip install "numpy==1.26.4" "dex_retargeting==0.4.1" "pin==2.7.0" "sapien==3.0.0b0" \
        "avp_stream==1.0" "grpcio==1.64.1" "protobuf==4.25.3" "meshcat==0.3.2" \
        "pytransform3d==3.6.1" pyyaml "pyzmq==26.0.3" "tornado==6.4.1" "tyro==0.8.5" tqdm \
        "opencv-python-headless==4.10.0.84" && \
    # sim_web_visualizer 0.6.0 pins numpy<=1.23.0 (upstream works around it with the legacy resolver);
    # only its meshcat client is imported by the server, so install it without deps
    pip install --no-deps "sim_web_visualizer==0.6.0"

# Companion server code (pinned) and dex-urdf robot models (pinned)
WORKDIR /ws
RUN git clone https://github.com/Dingry/bunny_teleop_server.git && cd bunny_teleop_server && \
    git checkout 6dcde4a && pip install --no-deps . && \
    chmod +x /usr/local/lib/python3.10/dist-packages/bunny_teleop_server/nodes/bimanual_hand_detector_node.py && \
    /bin/bash -c ". /opt/ros/humble/setup.bash && cd ros && colcon build"
RUN git clone https://github.com/dexsuite/dex-urdf.git && cd dex-urdf && \
    git checkout $(git rev-list -n 1 --before="2024-09-18" HEAD)

COPY . /ws/BunnyVisionPro
RUN pip install --no-deps -e /ws/BunnyVisionPro && \
    ln -s /ws/dex-urdf /ws/BunnyVisionPro/examples/retargeting/dex-urdf

WORKDIR /ws/BunnyVisionPro
CMD ["bash", "/ws/BunnyVisionPro/docker/run_demo.sh"]
