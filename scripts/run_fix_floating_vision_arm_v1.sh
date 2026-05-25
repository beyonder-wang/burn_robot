#!/usr/bin/env bash
set -e

ROOT_DIR="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT_DIR"

GPU_ID="${GPU_ID:-8}"

HOST_INPUT_SCENE="${INPUT_SCENE:-${ROOT_DIR}/outputs/burn_robot_scene_with_vision_arm_v1.usda}"
HOST_OUTPUT_SCENE="${OUTPUT_SCENE:-${ROOT_DIR}/outputs/burn_robot_scene_with_vision_arm_v2.usda}"

CONTAINER_INPUT_SCENE="/workspace/burn_robot_mvp/outputs/$(basename "$HOST_INPUT_SCENE")"
CONTAINER_OUTPUT_SCENE="/workspace/burn_robot_mvp/outputs/$(basename "$HOST_OUTPUT_SCENE")"

echo "========== Fix Floating Vision Arm V1 =========="
echo "[GPU_ID]                ${GPU_ID}"
echo "[ROOT_DIR]              ${ROOT_DIR}"
echo "[HOST_INPUT_SCENE]       ${HOST_INPUT_SCENE}"
echo "[HOST_OUTPUT_SCENE]      ${HOST_OUTPUT_SCENE}"
echo "[CONTAINER_INPUT_SCENE]  ${CONTAINER_INPUT_SCENE}"
echo "[CONTAINER_OUTPUT_SCENE] ${CONTAINER_OUTPUT_SCENE}"
echo "================================================"

if [ ! -f "$HOST_INPUT_SCENE" ]; then
    echo "[ERROR] Host input scene not found:"
    echo "$HOST_INPUT_SCENE"
    exit 1
fi

docker run --rm \
  --gpus "device=${GPU_ID}" \
  --entrypoint bash \
  -v "${ROOT_DIR}:/workspace/burn_robot_mvp:rw" \
  nvcr.io/nvidia/isaac-sim:4.0.0 \
  -lc "
    set -e
    cd /workspace/burn_robot_mvp

    echo '[CONTAINER] check input:'
    ls -lh '${CONTAINER_INPUT_SCENE}'

    INPUT_SCENE='${CONTAINER_INPUT_SCENE}' \
    OUTPUT_SCENE='${CONTAINER_OUTPUT_SCENE}' \
    /isaac-sim/python.sh scripts/fix_floating_vision_arm_v1.py

    echo
    echo '[CONTAINER] check output:'
    ls -lh '${CONTAINER_OUTPUT_SCENE}'
  "

echo
echo "========== Host output check =========="
ls -lh "$HOST_OUTPUT_SCENE"
echo "[DONE] $HOST_OUTPUT_SCENE"
