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

# Extracted trees can pick up the host umask, so check the SquashFS modes that
# Firejail and other non-owner launchers actually see.
if ! command -v unsquashfs >/dev/null 2>&1; then
  echo "unsquashfs is required to verify AppImage directory permissions" >&2
  exit 1
fi
OFFSET="$("$APPIMAGE" --appimage-offset)"
bad_modes="$(unsquashfs -ll -o "$OFFSET" "$APPIMAGE" | awk '
  $1 ~ /^d/ && $1 != "drwxr-xr-x" { print }
  $NF ~ /\/AppRun(\.gui)?$/ && $1 != "-rwxr-xr-x" { print }
')"
if [[ -n "$bad_modes" ]]; then
  echo "AppImage directories must be 755 and AppRun must be 755:" >&2
  printf '%s\n' "$bad_modes" >&2
  exit 1
fi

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
require_executable "${APP_DIR}/AppRun"
require_executable "${APP_DIR}/AppRun.gui"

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

echo "[appimage-smoke] AppImage command entry"
# Invoke the extracted AppRun directly. AppImage extract-and-run prints the
# unpacked tree, which would hide help and `ls` output on FUSE-less hosts.
help_text="$(APPDIR="$APP_DIR" "$APP_DIR/AppRun" -h)"
if ! grep -q 'isat_sfm_viewer' <<<"$help_text" || ! grep -q 'isat_sfm' <<<"$help_text"; then
  echo "AppImage -h did not describe GUI, Viewer, and CLI commands:" >&2
  printf '%s\n' "$help_text" >&2
  exit 1
fi
cli_list="$(APPDIR="$APP_DIR" "$APP_DIR/AppRun" ls)"
for required in isat_sfm_gui isat_sfm_viewer isat_sfm isat_project; do
  if ! grep -qx "$required" <<<"$cli_list"; then
    echo "AppImage ls did not list ${required}:" >&2
    printf '%s\n' "$cli_list" >&2
    exit 1
  fi
done
APPDIR="$APP_DIR" "$APP_DIR/AppRun" isat_project create -h >/dev/null
APPDIR="$APP_DIR" "$APP_DIR/AppRun" isat_sfm -h >/dev/null
if ! grep -q -- '--no-sandbox' "$APP_DIR/AppRun"; then
  echo "AppImage AppRun does not start the GUI with --no-sandbox" >&2
  exit 1
fi
if ! grep -q -- '--no-sandbox' "$APP_DIR/isat_sfm_viewer"; then
  echo "AppImage Viewer launcher does not pass --no-sandbox" >&2
  exit 1
fi

if [[ "${APPIMAGE_EXTRACT_AND_RUN:-}" != "1" ]] && "$APPIMAGE" ls >/dev/null 2>&1; then
  fuse_help="$("$APPIMAGE" -h)"
  if ! grep -q 'isat_sfm_viewer' <<<"$fuse_help"; then
    echo "AppImage -h via FUSE did not describe the Viewer" >&2
    exit 1
  fi
  fuse_list="$("$APPIMAGE" ls)"
  if ! grep -qx 'isat_sfm' <<<"$fuse_list" || ! grep -qx 'isat_sfm_viewer' <<<"$fuse_list"; then
    echo "AppImage ls via FUSE did not list GUI, Viewer, and CLI commands" >&2
    exit 1
  fi
  "$APPIMAGE" isat_sfm -h >/dev/null
fi
echo "[appimage-smoke] OK: desktop entry, permissions, Electron runtime, and AppImage command entry"
