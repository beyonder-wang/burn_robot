#!/usr/bin/env bash
set -e
set -o pipefail

cd /nvme-ssd/wangboyu/burn_robot_mvp

echo "========== Validate robot config =========="

docker rm -f isaac-sim-validate-robot-config 2>/dev/null || true

docker run --rm \
  --name isaac-sim-validate-robot-config \
  --gpus '"device=0"' \
  --network=host \
  -e ACCEPT_EULA=Y \
  -e PRIVACY_CONSENT=Y \
  -e NVIDIA_DRIVER_CAPABILITIES=all \
  -v /nvme-ssd/wangboyu:/nvme-ssd/wangboyu:rw \
  --entrypoint bash \
  nvcr.io/nvidia/isaac-sim:4.0.0 \
  -lc "cd /isaac-sim && ./python.sh /nvme-ssd/wangboyu/burn_robot_mvp/scripts/validate_robot_config.py" \
  | tee outputs/robot_config_validation_log.txt

echo
echo "========== Saved outputs =========="
ls -lh outputs/robot_config_validation.json outputs/robot_config_validation_log.txt
