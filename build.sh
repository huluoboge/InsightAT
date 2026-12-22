#!/usr/bin/env bash
# Simple local build entry point.
#   ./build.sh              Build the C++ command-line tools
#   ./build.sh gui          Build the desktop GUI and launchers
#   ./build.sh run-gui      Launch the already-built desktop GUI
#   ./build.sh package      Build one Linux AppImage containing GUI + CLI + viewer
#   ./build.sh release      Build the release-baseline AppImage in Docker
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BUILD_DIR="${INSIGHTAT_BUILD_DIR:-${ROOT}/build}"
MODE="${1:-cli}"

build_cli() {
  if [[ "${INSIGHTAT_SKIP_CLI_BUILD:-0}" == "1" ]]; then
    echo "[InsightAT] Skipping CLI rebuild; using ${BUILD_DIR}"
    return 0
  fi
  "${ROOT}/packaging/linux/build.sh"
}

ensure_node_tools() {
  if ! command -v node >/dev/null 2>&1 || ! command -v npm >/dev/null 2>&1; then
    echo "GUI build needs Node.js and npm. Install Node.js, then run ./build.sh gui again." >&2
    exit 1
  fi
}

case "$MODE" in
  cli)
    build_cli
    ;;
  gui)
    ensure_node_tools
    build_cli
    export ISAT_BIN_DIR="${ISAT_BIN_DIR:-${BUILD_DIR}}"
    bash "${ROOT}/packaging/electron/build_sfm_gui.sh" dir
    bash "${ROOT}/packaging/electron/write_local_launchers.sh"
    echo "GUI:    ${ROOT}/build/isat_sfm_gui"
    echo "Viewer: ${ROOT}/build/isat_sfm_viewer"
    ;;
  run-gui)
    GUI_LAUNCHER="${ROOT}/build/isat_sfm_gui"
    if [[ ! -x "$GUI_LAUNCHER" ]]; then
      echo "Build the GUI first with: ./build.sh gui" >&2
      exit 1
    fi
    exec "$GUI_LAUNCHER"
    ;;
  package)
    ensure_node_tools
    build_cli
    APPIMAGE_SKIP_OUTPUT=1 \
      INSIGHTAT_BUILD_DIR="${BUILD_DIR}" \
      bash "${ROOT}/packaging/appimage/build.sh"
    export ISAT_CLI_APPDIR="${ROOT}/build/packages/appimage/InsightAT.AppDir"
    bash "${ROOT}/packaging/electron/build_sfm_gui.sh" appimage
    bash "${ROOT}/packaging/electron/write_local_launchers.sh"
    shopt -s nullglob
    appimages=("${ROOT}"/build/sfm-gui/*.AppImage)
    shopt -u nullglob
    if [[ ${#appimages[@]} -ne 1 ]]; then
      echo "Expected exactly one desktop AppImage under ${ROOT}/build/sfm-gui, found ${#appimages[@]}" >&2
      exit 1
    fi
    bash "${ROOT}/packaging/appimage/smoke_test_desktop_appimage.sh" "${appimages[0]}"
    echo "Linux AppImage: ${appimages[0]}"
    echo "Run the GUI with: ${ROOT}/build/isat_sfm_gui"
    ;;
  release)
    command -v docker >/dev/null 2>&1 || {
      echo "Release packaging needs Docker. Install Docker, then run ./build.sh release." >&2
      exit 1
    }
    bash "${ROOT}/packaging/docker-build.sh" run
    echo "Linux release AppImage: ${ROOT}/build/packages/desktop/"
    ;;
  help|-h|--help)
    cat <<'HELP'
Usage: ./build.sh [command]

  cli      Build C++ command-line tools (default)
  gui      Build desktop GUI + Viewer executables under ./build/
  run-gui  Launch the already-built desktop GUI
  package  Build one Linux AppImage containing GUI + CLI + viewer
  release  Build release-baseline AppImage in Ubuntu 22.04 Docker (needs Docker)
  help     Show this help

Executables and packages are placed under ./build/.
HELP
    ;;
  *)
    echo "Unknown command: $MODE" >&2
    echo "Run ./build.sh help for usage." >&2
    exit 2
    ;;
esac
