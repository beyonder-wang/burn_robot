#!/usr/bin/env bash
set -e

ROOT_DIR="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT_DIR"

GPU_ID="${GPU_ID:-0}"

HOST_INPUT_SCENE="${INPUT_SCENE:-${ROOT_DIR}/outputs/burn_robot_scene_with_ur5e_ee_v0.usda}"
HOST_OUTPUT_SCENE="${OUTPUT_SCENE:-${ROOT_DIR}/outputs/burn_robot_scene_with_vision_arm_v1.usda}"

CONTAINER_INPUT_SCENE="/workspace/burn_robot_mvp/outputs/$(basename "$HOST_INPUT_SCENE")"
CONTAINER_OUTPUT_SCENE="/workspace/burn_robot_mvp/outputs/$(basename "$HOST_OUTPUT_SCENE")"

echo "========== Add Bed Vision Arm V1 =========="
echo "[GPU_ID]                 ${GPU_ID}"
echo "[ROOT_DIR]               ${ROOT_DIR}"
echo "[HOST_INPUT_SCENE]        ${HOST_INPUT_SCENE}"
echo "[HOST_OUTPUT_SCENE]       ${HOST_OUTPUT_SCENE}"
echo "[CONTAINER_INPUT_SCENE]   ${CONTAINER_INPUT_SCENE}"
echo "[CONTAINER_OUTPUT_SCENE]  ${CONTAINER_OUTPUT_SCENE}"
echo "==========================================="

if [ ! -f "$HOST_INPUT_SCENE" ]; then
    echo "[ERROR] Input scene not found on host:"
    echo "$HOST_INPUT_SCENE"
    exit 1
fi

mkdir -p "${ROOT_DIR}/outputs"

docker run --rm \
  --gpus "device=${GPU_ID}" \
  --entrypoint bash \
  -v "${ROOT_DIR}:/workspace/burn_robot_mvp:rw" \
  nvcr.io/nvidia/isaac-sim:4.0.0 \
  -lc "
    set -e
    cd /workspace/burn_robot_mvp

    echo '[CONTAINER] pwd:'
    pwd

    echo '[CONTAINER] check input scene:'
    ls -lh '${CONTAINER_INPUT_SCENE}'

    INPUT_SCENE='${CONTAINER_INPUT_SCENE}' \
    OUTPUT_SCENE='${CONTAINER_OUTPUT_SCENE}' \
    /isaac-sim/python.sh scripts/add_bed_vision_arm_v1.py

    echo '[CONTAINER] check output scene:'
    ls -lh '${CONTAINER_OUTPUT_SCENE}'
  "

echo "========== Host output check =========="
ls -lh "${HOST_OUTPUT_SCENE}"

echo "========== Done =========="
echo "[OUTPUT] ${HOST_OUTPUT_SCENE}"
