#!/usr/bin/env bash
# Validate one integrated desktop AppImage and its bundled CLI on the host OS.
# Packaged Electron ignores --version, and CI hosts have no DISPLAY, so the
# runtime check extracts the AppImage and queries Electron in Node mode.
set -euo pipefail

if [[ $# -ne 1 || ! -f "$1" ]]; then
  echo "Usage: $0 <desktop.AppImage>" >&2
  exit 2
fi

APPIMAGE="$(readlink -f "$1")"
[[ -x "$APPIMAGE" ]] || chmod +x "$APPIMAGE"

require_executable() {
  local path="$1"
  if [[ ! -x "$path" ]]; then
    echo "Missing executable in AppImage: $path" >&2
    exit 1
  fi
}

electron_runtime_version() {
  local binary="$1"
  ELECTRON_RUN_AS_NODE=1 "$binary" -p 'process.versions.electron'
}

TMP_DIR="$(mktemp -d "${TMPDIR:-/tmp}/insightat-appimage-smoke.XXXXXX")"
trap 'rm -rf "$TMP_DIR"' EXIT
(cd "$TMP_DIR" && "$APPIMAGE" --appimage-extract >/dev/null)
APP_DIR="${TMP_DIR}/squashfs-root"

desktop_count="$(find "$APP_DIR" -maxdepth 1 -type f -name '*.desktop' | wc -l)"
if [[ "$desktop_count" -ne 1 ]]; then
  echo "Expected exactly one desktop entry, found ${desktop_count}" >&2
  exit 1
fi

GUI_BIN="${APP_DIR}/isat_sfm_gui"
VIEWER_BIN="${APP_DIR}/sfm-viewer-app/isat_sfm_viewer"
require_executable "$GUI_BIN"
require_executable "$VIEWER_BIN"
require_executable "${APP_DIR}/isat_sfm_viewer"

echo "[appimage-smoke] Electron runtime"
gui_electron="$(electron_runtime_version "$GUI_BIN")"
viewer_electron="$(electron_runtime_version "$VIEWER_BIN")"
if [[ -z "$gui_electron" || "$gui_electron" != "$viewer_electron" ]]; then
  echo "GUI/Viewer Electron runtime mismatch: '${gui_electron}' vs '${viewer_electron}'" >&2
  exit 1
fi
echo "[appimage-smoke] Electron ${gui_electron}"

CLI_BIN="$(find "$APP_DIR" -type f -name isat_project -path '*/resources/bin/*' -print -quit)"
if [[ -z "$CLI_BIN" ]]; then
  echo "Bundled CLI isat_project was not found in the AppImage." >&2
  exit 1
fi
CLI_DIR="$(dirname "$CLI_BIN")"

echo "[appimage-smoke] bundled CLI"
LD_LIBRARY_PATH="${CLI_DIR}:${CLI_DIR}/lib:${LD_LIBRARY_PATH:-}" \
  "$CLI_BIN" create -h >/dev/null
echo "[appimage-smoke] OK: desktop entry, Electron runtime, and bundled CLI"
