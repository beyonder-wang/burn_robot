#!/usr/bin/env bash
set -e
set -o pipefail

cd /nvme-ssd/wangboyu/burn_robot_mvp

echo "========== Search joint preset V1 =========="

docker rm -f isaac-sim-search-joint-preset-v1 2>/dev/null || true

docker run --rm \
  --name isaac-sim-search-joint-preset-v1 \
  --gpus '"device=0"' \
  --network=host \
  -e ACCEPT_EULA=Y \
  -e PRIVACY_CONSENT=Y \
  -e NVIDIA_DRIVER_CAPABILITIES=all \
  -v /nvme-ssd/wangboyu:/nvme-ssd/wangboyu:rw \
  --entrypoint bash \
  nvcr.io/nvidia/isaac-sim:4.0.0 \
  -lc "cd /isaac-sim && ./python.sh /nvme-ssd/wangboyu/burn_robot_mvp/scripts/search_joint_preset_v1.py && chown -R $(id -u):$(id -g) /nvme-ssd/wangboyu/burn_robot_mvp/outputs" \
  | tee outputs/joint_preset_search_v1_log.txt

echo
echo "========== Saved outputs =========="
ls -lh outputs/joint_preset_search_v1.json outputs/joint_preset_search_v1_log.txt
find outputs/joint_preset_search_v1 -type f | head -20
