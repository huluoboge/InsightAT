#!/usr/bin/env bash
# Package InsightAT SfM GUI with the Viewer and CLI runtime for Linux / Windows.
# ISAT_CLI_APPDIR points to a Linux CLI AppDir; ISAT_BIN_DIR to staged Windows CLI files.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
SFM_GUI="$ROOT/sfm-gui"
SFM_VIEWER="$ROOT/sfm-viewer"
STAGING_BIN="$ROOT/staging/bin"
MODE="${1:-dir}"

echo "[build_sfm_gui] repo=$ROOT mode=$MODE"
chmod +x "$ROOT/scripts/package/sync_electron_version.sh"
"$ROOT/scripts/package/sync_electron_version.sh"

rm -rf "$STAGING_BIN"
mkdir -p "$STAGING_BIN"
if [[ -n "${ISAT_CLI_APPDIR:-}" ]]; then
  [[ -d "$ISAT_CLI_APPDIR/usr/bin" ]] || { echo "CLI AppDir missing usr/bin: $ISAT_CLI_APPDIR" >&2; exit 1; }
  echo "[build_sfm_gui] staging Linux CLI runtime from $ISAT_CLI_APPDIR"
  cp -a "$ISAT_CLI_APPDIR/usr/." "$STAGING_BIN/"
elif [[ -n "${ISAT_BIN_DIR:-}" && -d "$ISAT_BIN_DIR" ]]; then
  echo "[build_sfm_gui] staging CLI package from $ISAT_BIN_DIR"
  cp -a "$ISAT_BIN_DIR/." "$STAGING_BIN/"
elif [[ -d "$ROOT/build" ]]; then
  echo "[build_sfm_gui] staging local CLI binaries from $ROOT/build"
  shopt -s nullglob
  for f in "$ROOT/build"/isat_*; do
    cp -a "$f" "$STAGING_BIN/"
  done
  for f in "$ROOT/build"/*.so "$ROOT/build"/*.so.*; do
    [[ -e "$f" ]] || continue
    cp -a "$f" "$STAGING_BIN/" || true
  done
  shopt -u nullglob
else
  echo "CLI tools are not staged; set ISAT_CLI_APPDIR or ISAT_BIN_DIR." >&2
  exit 1
fi

echo "[build_sfm_gui] npm install (sfm-viewer)"
bash "$ROOT/scripts/package/npm_ci_with_retry.sh" "$SFM_VIEWER" "sfm-viewer"

echo "[build_sfm_gui] npm install (sfm-gui)"
bash "$ROOT/scripts/package/npm_ci_with_retry.sh" "$SFM_GUI" "sfm-gui"

echo "[build_sfm_gui] syntax check"
(cd "$SFM_VIEWER" && npm run check)
(cd "$SFM_GUI" && npm run check)

case "$MODE" in
  dir)
    (cd "$SFM_GUI" && npm run pack)
    ;;
  appimage)
    "$ROOT/scripts/package/build_sfm_viewer.sh" dir
    (cd "$SFM_GUI" && npm run pack:appimage)
    ;;
  deb)
    "$ROOT/scripts/package/build_sfm_viewer.sh" dir
    (cd "$SFM_GUI" && npm run pack:deb)
    ;;
  win|windows)
    "$ROOT/scripts/package/build_sfm_viewer.sh" win-dir
    (cd "$SFM_GUI" && npm run pack:win)
    ;;
  linux-all)
    # Build the Viewer directory first so afterPack can embed it into GUI packages.
    "$ROOT/scripts/package/build_sfm_viewer.sh" dir
    (cd "$SFM_GUI" && bash ../scripts/package/run_electron_builder.sh --linux dir AppImage deb)
    ;;
  *)
    echo "Usage: $0 [dir|appimage|deb|win|linux-all]" >&2
    exit 2
    ;;
esac

echo "[build_sfm_gui] done → $ROOT/dist/sfm-gui"
ls -la "$ROOT/dist/sfm-gui" || true
