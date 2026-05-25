#!/usr/bin/env bash
set -e
set -o pipefail

cd /nvme-ssd/wangboyu/burn_robot_mvp

echo "========== Recapture Numerical IK V1 Result =========="

docker rm -f isaac-sim-capture-ik-result-v1 2>/dev/null || true

docker run --rm \
  --name isaac-sim-capture-ik-result-v1 \
  --gpus '"device=0"' \
  --network=host \
  -e ACCEPT_EULA=Y \
  -e PRIVACY_CONSENT=Y \
  -e NVIDIA_DRIVER_CAPABILITIES=all \
  -v /nvme-ssd/wangboyu:/nvme-ssd/wangboyu:rw \
  --entrypoint bash \
  nvcr.io/nvidia/isaac-sim:4.0.0 \
  -lc "cd /isaac-sim && ./python.sh /nvme-ssd/wangboyu/burn_robot_mvp/scripts/capture_ik_result_v1.py && chown -R $(id -u):$(id -g) /nvme-ssd/wangboyu/burn_robot_mvp/outputs"

echo
echo "========== Saved images =========="
find outputs/numerical_ik_v1_recapture -type f | head -30
