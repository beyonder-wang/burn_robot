#!/usr/bin/env bash
set -e
set -o pipefail

cd /nvme-ssd/wangboyu/burn_robot_mvp

echo "========== Inspect robot structure =========="

docker rm -f isaac-sim-inspect-robot 2>/dev/null || true

docker run --rm \
  --name isaac-sim-inspect-robot \
  --gpus '"device=0"' \
  --network=host \
  -e ACCEPT_EULA=Y \
  -e PRIVACY_CONSENT=Y \
  -e NVIDIA_DRIVER_CAPABILITIES=all \
  -v /nvme-ssd/wangboyu:/nvme-ssd/wangboyu:rw \
  --entrypoint bash \
  nvcr.io/nvidia/isaac-sim:4.0.0 \
  -lc "cd /isaac-sim && ./python.sh /nvme-ssd/wangboyu/burn_robot_mvp/scripts/inspect_robot_structure.py" \
  | tee outputs/robot_structure_inspection.txt

echo
echo "========== Saved outputs =========="
ls -lh outputs/robot_structure_inspection.txt outputs/robot_structure_candidates.json
