#!/usr/bin/env bash
set -e
set -o pipefail

cd /nvme-ssd/wangboyu/burn_robot_mvp

echo "========== Test articulation control V1 =========="

docker rm -f isaac-sim-control-test-v1 2>/dev/null || true

docker run --rm \
  --name isaac-sim-control-test-v1 \
  --gpus '"device=0"' \
  --network=host \
  -e ACCEPT_EULA=Y \
  -e PRIVACY_CONSENT=Y \
  -e NVIDIA_DRIVER_CAPABILITIES=all \
  -v /nvme-ssd/wangboyu:/nvme-ssd/wangboyu:rw \
  --entrypoint bash \
  nvcr.io/nvidia/isaac-sim:4.0.0 \
  -lc "cd /isaac-sim && ./python.sh /nvme-ssd/wangboyu/burn_robot_mvp/scripts/test_articulation_control_v1.py && chown -R $(id -u):$(id -g) /nvme-ssd/wangboyu/burn_robot_mvp/outputs" \
  | tee outputs/robot_control_test_v1_log.txt

echo
echo "========== Saved outputs =========="
ls -lh outputs/robot_control_test_v1.json outputs/robot_control_test_v1_log.txt
find outputs/robot_control_test_v1 -type f | head -20
