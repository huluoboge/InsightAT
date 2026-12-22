#!/usr/bin/env bash
# Validate one integrated desktop AppImage and its bundled CLI on the host OS.
set -euo pipefail

if [[ $# -ne 1 || ! -f "$1" ]]; then
  echo "Usage: $0 <desktop.AppImage>" >&2
  exit 2
fi

APPIMAGE="$(readlink -f "$1")"
[[ -x "$APPIMAGE" ]] || chmod +x "$APPIMAGE"

echo "[appimage-smoke] Electron runtime"
APPIMAGE_EXTRACT_AND_RUN=1 "$APPIMAGE" --no-sandbox --version

TMP_DIR="$(mktemp -d "${TMPDIR:-/tmp}/insightat-appimage-smoke.XXXXXX")"
trap 'rm -rf "$TMP_DIR"' EXIT
(cd "$TMP_DIR" && "$APPIMAGE" --appimage-extract >/dev/null)
APP_DIR="${TMP_DIR}/squashfs-root"

desktop_count="$(find "${APP_DIR}/usr/share/applications" -maxdepth 1 -type f -name '*.desktop' | wc -l)"
if [[ "$desktop_count" -ne 1 ]]; then
  echo "Expected exactly one desktop entry, found ${desktop_count}" >&2
  exit 1
fi

CLI_BIN="$(find "$APP_DIR" -type f -name isat_project -path '*/resources/bin/*' -print -quit)"
if [[ -z "$CLI_BIN" ]]; then
  echo "Bundled CLI isat_project was not found in the AppImage." >&2
  exit 1
fi
CLI_DIR="$(dirname "$CLI_BIN")"

echo "[appimage-smoke] bundled CLI"
LD_LIBRARY_PATH="${CLI_DIR}:${CLI_DIR}/lib:${LD_LIBRARY_PATH:-}" \
  "$CLI_BIN" create -h >/dev/null
echo "[appimage-smoke] OK: one desktop entry and bundled CLI"
