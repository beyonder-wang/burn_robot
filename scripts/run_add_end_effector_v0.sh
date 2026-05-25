#!/usr/bin/env bash
set -e

cd /nvme-ssd/wangboyu/burn_robot_mvp

docker rm -f isaac-sim-add-ee-v0 2>/dev/null || true

docker run --rm \
  --name isaac-sim-add-ee-v0 \
  --gpus '"device=0"' \
  --network=host \
  -e ACCEPT_EULA=Y \
  -e PRIVACY_CONSENT=Y \
  -e NVIDIA_DRIVER_CAPABILITIES=all \
  -v /nvme-ssd/wangboyu:/nvme-ssd/wangboyu:rw \
  --entrypoint bash \
  nvcr.io/nvidia/isaac-sim:4.0.0 \
  -lc "cd /isaac-sim && ./python.sh /nvme-ssd/wangboyu/burn_robot_mvp/scripts/add_end_effector_v0.py"

echo
echo "========== End Effector V0 outputs =========="
ls -lh outputs/burn_robot_scene_with_ur5e_ee_v0.usda outputs/end_effector_v0_info.json
echo
cat outputs/end_effector_v0_info.json
