#!/usr/bin/env bash
# Build / extract InsightAT release packages via Docker (CUDA 12.8).
#
# The release AppImage is built on Ubuntu 22.04, then checked on 24.04.
#
# Usage:
#   ./packaging/docker-build.sh build     # Build image (~1–2h first time)
#   ./packaging/docker-build.sh extract   # Copy the desktop AppImage to ./build/packages/desktop
#   ./packaging/docker-build.sh run       # build + extract
#   ./packaging/docker-build.sh shell     # Interactive shell
#   ./packaging/docker-build.sh clean
#
# Override:
#   VERSION / INSIGHTAT_VERSION
#   CMAKE_CUDA_ARCHITECTURES
#   IMAGE_NAME

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
PACKAGE_ROOT="${REPO_ROOT}/build/packages/desktop"
UBUNTU_VERSION="${UBUNTU_VERSION:-22.04}"
BASE_VERSION="$(tr -d '[:space:]' < "${REPO_ROOT}/VERSION" 2>/dev/null || echo "0.1.0")"
INSIGHTAT_VERSION="${INSIGHTAT_VERSION:-${VERSION:-${BASE_VERSION}-cuda12.8}}"
CMAKE_CUDA_ARCHITECTURES="${CMAKE_CUDA_ARCHITECTURES:-60;61;70;75;80;86;89;90-virtual}"

case "${UBUNTU_VERSION}" in
  22.04)
    DOCKERFILE="${DOCKERFILE:-${SCRIPT_DIR}/Dockerfile}"
    IMAGE_NAME="${IMAGE_NAME:-insightat:cuda12.8-ubuntu22.04}"
    CONTAINER_NAME="${CONTAINER_NAME:-insightat-build-cuda12.8-ubuntu22.04}"
    ;;
  *)
    echo "ERROR: release AppImages are built on Ubuntu 22.04; use Ubuntu 24.04 for compatibility testing." >&2
    exit 1
    ;;
esac

help() {
  sed -n '2,18p' "$0"
  echo ""
  echo "Commands: build | extract | run | shell | clean | help"
  echo "Env: UBUNTU_VERSION=22.04  IMAGE_NAME  DOCKERFILE  CONTAINER_NAME"
  echo "     VERSION  INSIGHTAT_VERSION  CMAKE_CUDA_ARCHITECTURES"
}

cmd_build() {
  echo "Building ${IMAGE_NAME} from ${DOCKERFILE} (Ubuntu ${UBUNTU_VERSION})"
  echo "  INSIGHTAT_VERSION=${INSIGHTAT_VERSION}"
  echo "  CMAKE_CUDA_ARCHITECTURES=${CMAKE_CUDA_ARCHITECTURES}"
  docker build --progress=plain \
    --build-arg "CMAKE_CUDA_ARCHITECTURES=${CMAKE_CUDA_ARCHITECTURES}" \
    --build-arg "INSIGHTAT_VERSION=${INSIGHTAT_VERSION}" \
    -t "${IMAGE_NAME}" \
    -f "${DOCKERFILE}" \
    "${REPO_ROOT}"
  echo "Build complete: ${IMAGE_NAME}"
}

cmd_shell() {
  docker run --rm --gpus all -it "${IMAGE_NAME}" bash
}

cmd_extract() {
  echo "Extracting packages from ${IMAGE_NAME} ..."
  docker rm -f "${CONTAINER_NAME}" >/dev/null 2>&1 || true
  docker create --name "${CONTAINER_NAME}" "${IMAGE_NAME}"
  rm -rf "${PACKAGE_ROOT}"
  mkdir -p "${PACKAGE_ROOT}"
  docker cp "${CONTAINER_NAME}:/workspace/insightat/build/release/." "${PACKAGE_ROOT}/"
  docker rm "${CONTAINER_NAME}"
  echo "Desktop AppImage: ${PACKAGE_ROOT}/"
  ls -lh "${PACKAGE_ROOT}"/*.AppImage
  ls -lh "${PACKAGE_ROOT}"/*.sha256
}

cmd_run() {
  cmd_build
  cmd_extract
}

cmd_clean() {
  docker rm -f "${CONTAINER_NAME}" 2>/dev/null || true
  docker rmi "${IMAGE_NAME}" 2>/dev/null || true
  rm -rf "${PACKAGE_ROOT}"
  echo "Done."
}

case "${1:-help}" in
  build)   cmd_build ;;
  shell)   cmd_shell ;;
  extract) cmd_extract ;;
  run)     cmd_run ;;
  clean)   cmd_clean ;;
  help|*)  help ;;
esac
