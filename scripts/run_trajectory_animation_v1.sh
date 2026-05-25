#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "$0")/.." && pwd)"
GPU_ID="${GPU_ID:-0}"
CAPTURE_VIEWS="${CAPTURE_VIEWS:-overview,tool}"
FRAME_STRIDE="${FRAME_STRIDE:-1}"
FPS="${FPS:-15}"

SCENE_PATH="${ROOT_DIR}/outputs/burn_robot_scene_with_ur5e_ee_v0.usda"
IK_JSON="${ROOT_DIR}/outputs/treatment_tip_ik_v2/treatment_tip_ik_v2.json"
PY_SCRIPT="${ROOT_DIR}/scripts/trajectory_animation_v1.py"
OUT_ROOT="${ROOT_DIR}/outputs/trajectory_animation_v1"

echo "========== Trajectory Animation V1 =========="
echo "[GPU_ID]        ${GPU_ID}"
echo "[ROOT]          ${ROOT_DIR}"
echo "[SCENE]         ${SCENE_PATH}"
echo "[IK_JSON]       ${IK_JSON}"
echo "[SCRIPT]        ${PY_SCRIPT}"
echo "[CAPTURE_VIEWS] ${CAPTURE_VIEWS}"
echo "[FRAME_STRIDE]  ${FRAME_STRIDE}"

if [ ! -f "${SCENE_PATH}" ]; then
  echo "[ERROR] Scene file not found: ${SCENE_PATH}"
  exit 1
fi

if [ ! -f "${IK_JSON}" ]; then
  echo "[ERROR] IK result json not found: ${IK_JSON}"
  exit 1
fi

if [ ! -f "${PY_SCRIPT}" ]; then
  echo "[ERROR] Python script not found: ${PY_SCRIPT}"
  exit 1
fi

rm -rf "${OUT_ROOT}"
mkdir -p "${OUT_ROOT}"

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
    ls -lh /workspace/burn_robot_mvp/outputs/burn_robot_scene_with_ur5e_ee_v0.usda
    ls -lh /workspace/burn_robot_mvp/outputs/treatment_tip_ik_v2/treatment_tip_ik_v2.json
    ls -lh /workspace/burn_robot_mvp/scripts/trajectory_animation_v1.py

    echo '========== Run trajectory animation =========='
    BURN_ROBOT_ROOT=/workspace/burn_robot_mvp \
    TRAJ_SCENE=/workspace/burn_robot_mvp/outputs/burn_robot_scene_with_ur5e_ee_v0.usda \
    IK_JSON=/workspace/burn_robot_mvp/outputs/treatment_tip_ik_v2/treatment_tip_ik_v2.json \
    TRAJ_OUT_ROOT=/workspace/burn_robot_mvp/outputs/trajectory_animation_v1 \
    CAPTURE_VIEWS='${CAPTURE_VIEWS}' \
    FRAME_STRIDE='${FRAME_STRIDE}' \
    /isaac-sim/python.sh /workspace/burn_robot_mvp/scripts/trajectory_animation_v1.py
  "

echo "========== Make mp4 if ffmpeg exists =========="

if command -v ffmpeg >/dev/null 2>&1; then
  IFS=',' read -ra VIEW_LIST <<< "${CAPTURE_VIEWS}"

  for view in "${VIEW_LIST[@]}"; do
    view="$(echo "$view" | xargs)"
    VIEW_DIR="${OUT_ROOT}/${view}"

    if [ -d "${VIEW_DIR}" ] && ls "${VIEW_DIR}"/frame_*.png >/dev/null 2>&1; then
      echo "[MP4] ${view}"
      ffmpeg -y \
        -framerate "${FPS}" \
        -i "${VIEW_DIR}/frame_%04d.png" \
        -vf "format=yuv420p" \
        "${OUT_ROOT}/trajectory_${view}.mp4" >/dev/null 2>&1 || true
    fi
  done
else
  echo "[WARN] ffmpeg not found on host. PNG frames are still generated."
  echo "[WARN] You can install ffmpeg later or download the PNG sequence."
fi

echo "========== Trajectory Animation V1 done =========="
find "${OUT_ROOT}" -maxdepth 2 -type f | head -80
ls -lh "${OUT_ROOT}"/*.mp4 2>/dev/null || true
ls -lh "${ROOT_DIR}/outputs/burn_robot_scene_trajectory_animation_v1_end.usda" 2>/dev/null || true
