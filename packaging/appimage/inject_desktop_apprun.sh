#!/usr/bin/env bash
# Replace a desktop AppImage AppRun so -h, ls, GUI, Viewer, and isat_* all work.
set -euo pipefail

if [[ $# -ne 1 || ! -f "$1" ]]; then
  echo "Usage: $0 <desktop.AppImage>" >&2
  exit 2
fi

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
APPRUN_SRC="${SCRIPT_DIR}/desktop_AppRun"
APPIMAGE="$(readlink -f "$1")"

if [[ ! -f "$APPRUN_SRC" ]]; then
  echo "Missing AppRun source: $APPRUN_SRC" >&2
  exit 1
fi
if ! command -v mksquashfs >/dev/null 2>&1 || ! command -v unsquashfs >/dev/null 2>&1; then
  echo "inject_desktop_apprun.sh needs squashfs-tools (mksquashfs, unsquashfs)." >&2
  exit 1
fi

chmod +x "$APPIMAGE"
TMP_DIR="$(mktemp -d "${TMPDIR:-/tmp}/insightat-apprun.XXXXXX")"
cleanup() {
  rm -rf "$TMP_DIR"
}
trap cleanup EXIT

OFFSET="$("$APPIMAGE" --appimage-offset)"
dd if="$APPIMAGE" of="${TMP_DIR}/runtime" bs="$OFFSET" count=1 status=none
tail -c +$((OFFSET + 1)) "$APPIMAGE" > "${TMP_DIR}/payload.squashfs"
COMP="$(unsquashfs -s "${TMP_DIR}/payload.squashfs" | awk '/^Compression / { print $2; exit }')"
COMP="${COMP:-gzip}"

(
  cd "$TMP_DIR"
  "$APPIMAGE" --appimage-extract >/dev/null
)

APP_DIR="${TMP_DIR}/squashfs-root"
if [[ ! -f "${APP_DIR}/AppRun" ]]; then
  echo "AppImage is missing AppRun: $APPIMAGE" >&2
  exit 1
fi
if [[ ! -f "${APP_DIR}/AppRun.gui" ]]; then
  mv "${APP_DIR}/AppRun" "${APP_DIR}/AppRun.gui"
fi
cp -a "$APPRUN_SRC" "${APP_DIR}/AppRun"
# --appimage-extract can leave directories as 0700. Direct launches still work
# for the mounting user, but a non-owner launcher such as Firejail then fails
# with Permission denied on AppRun. Keep AppImage directories world-traversable.
chmod -R a+rX "${APP_DIR}"
find "${APP_DIR}" -type d -exec chmod 755 {} +
chmod 755 "${APP_DIR}/AppRun" "${APP_DIR}/AppRun.gui"

mksquashfs "$APP_DIR" "${TMP_DIR}/new.squashfs" \
  -root-owned -noappend -comp "$COMP" >/dev/null
cat "${TMP_DIR}/runtime" "${TMP_DIR}/new.squashfs" > "${TMP_DIR}/new.AppImage"
chmod +x "${TMP_DIR}/new.AppImage"
mv -f "${TMP_DIR}/new.AppImage" "$APPIMAGE"
echo "[inject-apprun] CLI entry ready: $APPIMAGE"
