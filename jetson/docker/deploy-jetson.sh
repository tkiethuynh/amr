#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"
JETSON_HOST="${JETSON_HOST:-jetson}"
IMAGE_NAME="${IMAGE_NAME:-amr-ros2:humble}"
COLCON_JOBS="${COLCON_JOBS:-4}"

echo "[1/4] Building ${IMAGE_NAME} for linux/arm64 (COLCON_JOBS=${COLCON_JOBS})..."
cd "${REPO_ROOT}"
docker buildx build \
  --platform linux/arm64 \
  --load \
  --build-arg "COLCON_JOBS=${COLCON_JOBS}" \
  -t "${IMAGE_NAME}" \
  -f jetson/docker/Dockerfile .

echo "[2/4] Syncing jetson/docker/ config to ${JETSON_HOST}:~/amr/..."
tar -C "${REPO_ROOT}" -cf - jetson/docker | ssh "${JETSON_HOST}" "mkdir -p ~/amr && tar -C ~/amr -xf -"

echo "[3/4] Streaming ${IMAGE_NAME} to ${JETSON_HOST}..."
docker save "${IMAGE_NAME}" | gzip | ssh "${JETSON_HOST}" "gunzip | docker load"

echo "[4/4] Starting container on ${JETSON_HOST}..."
ssh "${JETSON_HOST}" "cd ~/amr/jetson/docker && docker compose up -d --no-build --force-recreate"
