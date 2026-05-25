#!/usr/bin/env bash
set -e

docker rm -f isaac-sim-burn-live 2>/dev/null || true
docker rm -f isaac-sim-burn-capture 2>/dev/null || true

echo "[OK] Isaac Sim containers stopped."
