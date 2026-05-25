#!/usr/bin/env bash
set -e

cd /nvme-ssd/wangboyu/burn_robot_mvp

VIEW="${CAPTURE_VIEW:-overview}"
SCENE="${CAPTURE_SCENE_PATH:-/nvme-ssd/wangboyu/burn_robot_mvp/outputs/burn_robot_scene_with_ur5e.usda}"
OUT_ROOT="${CAPTURE_OUT_ROOT:-/nvme-ssd/wangboyu/burn_robot_mvp/outputs/scene_check}"

echo "========== Run capture scene =========="
echo "[INFO] CAPTURE_VIEW=${VIEW}"
echo "[INFO] CAPTURE_SCENE_PATH=${SCENE}"
echo "[INFO] CAPTURE_OUT_ROOT=${OUT_ROOT}"

docker rm -f isaac-sim-burn-capture 2>/dev/null || true

echo
echo "========== Clean old capture outputs =========="
docker run --rm \
  --entrypoint bash \
  -v /nvme-ssd/wangboyu:/nvme-ssd/wangboyu:rw \
  nvcr.io/nvidia/isaac-sim:4.0.0 \
  -lc "rm -rf ${OUT_ROOT} && mkdir -p ${OUT_ROOT} && chown -R $(id -u):$(id -g) ${OUT_ROOT}"

echo
echo "========== Start Isaac Sim capture =========="
docker run --rm \
  --name isaac-sim-burn-capture \
  --gpus '"device=0"' \
  --network=host \
  -e ACCEPT_EULA=Y \
  -e PRIVACY_CONSENT=Y \
  -e NVIDIA_DRIVER_CAPABILITIES=all \
  -e CAPTURE_VIEW="${VIEW}" \
  -e CAPTURE_SCENE_PATH="${SCENE}" \
  -e CAPTURE_OUT_ROOT="${OUT_ROOT}" \
  -v /nvme-ssd/wangboyu:/nvme-ssd/wangboyu:rw \
  --entrypoint bash \
  nvcr.io/nvidia/isaac-sim:4.0.0 \
  -lc "cd /isaac-sim && ./python.sh /nvme-ssd/wangboyu/burn_robot_mvp/scripts/capture_scene.py && chown -R $(id -u):$(id -g) ${OUT_ROOT}"

echo
echo "========== Capture finished =========="
find "${OUT_ROOT}" -type f | head -30
