\#!/usr/bin/env bash
set -e

cd /nvme-ssd/wangboyu/burn_robot_mvp

GPU_ID="${GPU_ID:-0}"

echo "========== TreatmentTip IK V1 =========="
echo "[GPU_ID] ${GPU_ID}"

docker run --rm \
  --name isaac-sim-treatment-tip-ik-v1 \
  --gpus "device=${GPU_ID}" \
  --network=host \
  -e ACCEPT_EULA=Y \
  -e PRIVACY_CONSENT=Y \
  -e NVIDIA_DRIVER_CAPABILITIES=all \
  -v /nvme-ssd/wangboyu:/nvme-ssd/wangboyu:rw \
  --entrypoint bash \
  nvcr.io/nvidia/isaac-sim:4.0.0 \
  -lc "cd /isaac-sim && ./python.sh /nvme-ssd/wangboyu/burn_robot_mvp/scripts/treatment_tip_ik_v1.py"

docker run --rm \
  --entrypoint bash \
  -v /nvme-ssd/wangboyu:/nvme-ssd/wangboyu:rw \
  nvcr.io/nvidia/isaac-sim:4.0.0 \
  -lc "chown -R $(id -u):$(id -g) /nvme-ssd/wangboyu/burn_robot_mvp/outputs/treatment_tip_ik_v1 /nvme-ssd/wangboyu/burn_robot_mvp/outputs/burn_robot_scene_treatment_tip_ik_v1.usda || true"

echo "========== TreatmentTip IK V1 done =========="
ls -lh outputs/treatment_tip_ik_v1/treatment_tip_ik_v1.json || true
ls -lh outputs/burn_robot_scene_treatment_tip_ik_v1.usda || true