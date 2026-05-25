#!/usr/bin/env bash
set -e

cd /nvme-ssd/wangboyu/burn_robot_mvp

echo "========== Run coordinate mapping =========="

docker rm -f isaac-sim-coordinate-mapping 2>/dev/null || true

docker run --rm \
  --name isaac-sim-coordinate-mapping \
  --gpus '"device=0"' \
  --network=host \
  -e ACCEPT_EULA=Y \
  -e PRIVACY_CONSENT=Y \
  -e NVIDIA_DRIVER_CAPABILITIES=all \
  -v /nvme-ssd/wangboyu:/nvme-ssd/wangboyu:rw \
  --entrypoint bash \
  nvcr.io/nvidia/isaac-sim:4.0.0 \
  -lc "cd /isaac-sim && ./python.sh /nvme-ssd/wangboyu/burn_robot_mvp/scripts/run_inside_isaac.py /nvme-ssd/wangboyu/burn_robot_mvp/scripts/run_coordinate_mapping.py && chown -R $(id -u):$(id -g) /nvme-ssd/wangboyu/burn_robot_mvp/outputs"

echo "========== Coordinate mapping finished =========="
ls -lh outputs/world_targets.json
