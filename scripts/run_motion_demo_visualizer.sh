#!/usr/bin/env bash
set -e

cd /nvme-ssd/wangboyu/burn_robot_mvp

echo "========== Run motion demo visualizer =========="

docker rm -f isaac-sim-motion-demo-viz 2>/dev/null || true

docker run --rm \
  --name isaac-sim-motion-demo-viz \
  --gpus '"device=0"' \
  --network=host \
  -e ACCEPT_EULA=Y \
  -e PRIVACY_CONSENT=Y \
  -e NVIDIA_DRIVER_CAPABILITIES=all \
  -v /nvme-ssd/wangboyu:/nvme-ssd/wangboyu:rw \
  --entrypoint bash \
  nvcr.io/nvidia/isaac-sim:4.0.0 \
  -lc "cd /isaac-sim && ./python.sh /nvme-ssd/wangboyu/burn_robot_mvp/scripts/run_inside_isaac.py /nvme-ssd/wangboyu/burn_robot_mvp/scripts/run_motion_demo_visualizer.py && chown -R $(id -u):$(id -g) /nvme-ssd/wangboyu/burn_robot_mvp/outputs"

echo "========== Motion demo visualizer finished =========="
ls -lh outputs/burn_robot_scene_motion_demo_v1.usda
