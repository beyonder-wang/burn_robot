#!/usr/bin/env bash
set -e

cd /nvme-ssd/wangboyu/burn_robot_mvp

echo "========== Stop old Isaac containers =========="
bash scripts/stop_isaac.sh

echo
echo "========== Rebuild basic medical-bed scene =========="
docker run --rm \
  --name isaac-sim-rebuild-basic \
  --gpus '"device=0"' \
  --network=host \
  -e ACCEPT_EULA=Y \
  -e PRIVACY_CONSENT=Y \
  -e NVIDIA_DRIVER_CAPABILITIES=all \
  -v /nvme-ssd/wangboyu:/nvme-ssd/wangboyu:rw \
  --entrypoint bash \
  nvcr.io/nvidia/isaac-sim:4.0.0 \
  -lc "cd /isaac-sim && ./python.sh /nvme-ssd/wangboyu/burn_robot_mvp/scripts/run_inside_isaac.py /nvme-ssd/wangboyu/burn_robot_mvp/01_build_scene.py"

echo
echo "========== Rebuild UR5e scene =========="
docker run --rm \
  --name isaac-sim-rebuild-ur5e \
  --gpus '"device=0"' \
  --network=host \
  -e ACCEPT_EULA=Y \
  -e PRIVACY_CONSENT=Y \
  -e NVIDIA_DRIVER_CAPABILITIES=all \
  -v /nvme-ssd/wangboyu:/nvme-ssd/wangboyu:rw \
  --entrypoint bash \
  nvcr.io/nvidia/isaac-sim:4.0.0 \
  -lc "cd /isaac-sim && ./python.sh /nvme-ssd/wangboyu/burn_robot_mvp/scripts/run_inside_isaac.py /nvme-ssd/wangboyu/burn_robot_mvp/01_make_usda_scene.py"

echo
echo "========== Fix output permissions =========="
docker run --rm \
  --entrypoint bash \
  -v /nvme-ssd/wangboyu:/nvme-ssd/wangboyu:rw \
  nvcr.io/nvidia/isaac-sim:4.0.0 \
  -lc "chown -R $(id -u):$(id -g) /nvme-ssd/wangboyu/burn_robot_mvp/outputs"

echo
echo "========== Done =========="
ls -lh outputs
