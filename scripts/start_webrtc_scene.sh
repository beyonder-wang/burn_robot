#!/usr/bin/env bash
set -e

docker rm -f isaac-sim-burn-live 2>/dev/null || true

docker run -d \
  --name isaac-sim-burn-live \
  --gpus '"device=0"' \
  --network=host \
  -e ACCEPT_EULA=Y \
  -e PRIVACY_CONSENT=Y \
  -e NVIDIA_DRIVER_CAPABILITIES=all \
  -v /nvme-ssd/wangboyu:/nvme-ssd/wangboyu:rw \
  -v /nvme-ssd/wangboyu/isaac_docker/cache/kit:/isaac-sim/kit/cache:rw \
  -v /nvme-ssd/wangboyu/isaac_docker/cache/ov:/root/.cache/ov:rw \
  -v /nvme-ssd/wangboyu/isaac_docker/cache/pip:/root/.cache/pip:rw \
  -v /nvme-ssd/wangboyu/isaac_docker/cache/glcache:/root/.cache/nvidia/GLCache:rw \
  -v /nvme-ssd/wangboyu/isaac_docker/cache/computecache:/root/.nv/ComputeCache:rw \
  -v /nvme-ssd/wangboyu/isaac_docker/logs:/root/.nvidia-omniverse/logs:rw \
  -v /nvme-ssd/wangboyu/isaac_docker/data:/root/.local/share/ov/data:rw \
  -v /nvme-ssd/wangboyu/isaac_docker/documents:/root/Documents:rw \
  --entrypoint bash \
  nvcr.io/nvidia/isaac-sim:4.0.0 \
  -lc "cd /isaac-sim && ./runheadless.webrtc.sh --exec /nvme-ssd/wangboyu/burn_robot_mvp/scripts/load_scene_webrtc.py --/app/livestream/publicEndpointAddress=172.18.36.110 --/app/livestream/port=49100 --/app/renderer/resolution/width=960 --/app/renderer/resolution/height=540"

echo "[OK] Isaac Sim WebRTC container started."
echo "Use: docker logs -f isaac-sim-burn-live"
