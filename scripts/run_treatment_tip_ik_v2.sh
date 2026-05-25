#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "$0")/.." && pwd)"
GPU_ID="${GPU_ID:-0}"

SCENE_PATH="${ROOT_DIR}/outputs/burn_robot_scene_with_ur5e_ee_v0.usda"
PY_SCRIPT="${ROOT_DIR}/scripts/treatment_tip_ik_v2.py"

UR5E_REAL="/nvme-ssd/wangboyu/isaac_docker/workspace/ur5e_isaac/ur5e_isaac.usd"
UR5E_ALIAS="/nvme-ssd/wangboyu/isaac_docker/workspace/ur5e_isaac.usd"

echo "========== TreatmentTip IK V2 =========="
echo "[GPU_ID] ${GPU_ID}"
echo "[ROOT]   ${ROOT_DIR}"
echo "[SCENE]  ${SCENE_PATH}"
echo "[SCRIPT] ${PY_SCRIPT}"

if [ ! -f "${SCENE_PATH}" ]; then
  echo "[ERROR] Scene file not found: ${SCENE_PATH}"
  exit 1
fi

if [ ! -f "${PY_SCRIPT}" ]; then
  echo "[ERROR] Python script not found: ${PY_SCRIPT}"
  exit 1
fi

if [ ! -f "${UR5E_REAL}" ]; then
  echo "[ERROR] Real UR5e asset not found: ${UR5E_REAL}"
  echo "Try:"
  echo "find /nvme-ssd/wangboyu -type f \\( -iname 'ur5e_isaac.usd' -o -iname '*ur5e*.usd' -o -iname '*ur5e*.usda' \\)"
  exit 1
fi

mkdir -p /nvme-ssd/wangboyu/isaac_docker/workspace
ln -sf "${UR5E_REAL}" "${UR5E_ALIAS}"

echo "[CHECK] Host UR5e asset:"
ls -lh "${UR5E_REAL}"
ls -lh "${UR5E_ALIAS}"

mkdir -p "${ROOT_DIR}/outputs/treatment_tip_ik_v2"

docker run --rm \
  --gpus "device=${GPU_ID}" \
  --entrypoint bash \
  -v "${ROOT_DIR}:/workspace/burn_robot_mvp:rw" \
  -v "/nvme-ssd/wangboyu:/nvme-ssd/wangboyu:rw" \
  nvcr.io/nvidia/isaac-sim:4.0.0 \
  -lc "
    set -e
    cd /workspace/burn_robot_mvp

    echo '========== Container path check =========='
    ls -lh /nvme-ssd/wangboyu/isaac_docker/workspace/ur5e_isaac/ur5e_isaac.usd
    ls -lh /nvme-ssd/wangboyu/isaac_docker/workspace/ur5e_isaac.usd
    ls -lh /workspace/burn_robot_mvp/outputs/burn_robot_scene_with_ur5e_ee_v0.usda
    ls -lh /workspace/burn_robot_mvp/scripts/treatment_tip_ik_v2.py

    echo '========== Run TreatmentTip IK V2 =========='
    /isaac-sim/python.sh /workspace/burn_robot_mvp/scripts/treatment_tip_ik_v2.py
  "

echo "========== TreatmentTip IK V2 done =========="
ls -lh "${ROOT_DIR}/outputs/treatment_tip_ik_v2" || true
ls -lh "${ROOT_DIR}/outputs/burn_robot_scene_treatment_tip_ik_v2.usda" || true
