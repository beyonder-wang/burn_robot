#!/usr/bin/env bash

echo "========== Docker Container =========="
docker ps | grep isaac || echo "No Isaac Sim container is running."

echo
echo "========== Streaming Ports =========="
ss -lntu | grep -E "8211|49100|47998|479|480|490|491" || echo "No streaming ports found."

echo
echo "========== Recent Logs =========="
docker logs --tail 120 isaac-sim-burn-live 2>/dev/null | grep -Ei "WebRTC|LOAD_SCENE|open_stage|Scene should|error|failed|loaded" || true
