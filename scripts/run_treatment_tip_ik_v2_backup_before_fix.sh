#!/usr/bin/env bash
set -e

ROOT_DIR="$(cd "$(dirname "$0")/.." && pwd)"
GPU_ID="${GPU_ID:-0}"

echo "========== TreatmentTip IK V2 =========="
echo "[GPU_ID] ${GPU_ID}"
echo "[ROOT]   ${ROOT_DIR}"

docker run --rm \
  --gpus "device=${GPU_ID}" \
  --entrypoint bash \
  -v "${ROOT_DIR}:/workspace/burn_robot_mvp:rw" \
  nvcr.io/nvidia/isaac-sim:4.0.0 \
  -lc "
    cd /workspace/burn_robot_mvp
    /isaac-sim/python.sh scripts/treatment_tip_ik_v2.py
    ls -lh outputs/treatment_tip_ik_v2/treatment_tip_ik_v2.json outputs/burn_robot_scene_treatment_tip_ik_v2.usda
  "