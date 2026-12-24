#!/usr/bin/env bash
# Package InsightAT SfM GUI (+ embedded sfm-viewer sources) for Linux / Windows.
# Optional: set ISAT_BIN_DIR to a directory containing isat_* binaries to bundle them.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
SFM_GUI="$ROOT/sfm-gui"
SFM_VIEWER="$ROOT/sfm-viewer"
STAGING_BIN="$ROOT/build/staging/bin"
MODE="${1:-dir}"

echo "[build_sfm_gui] repo=$ROOT mode=$MODE"
chmod +x "$ROOT/packaging/electron/sync_electron_version.sh"
"$ROOT/packaging/electron/sync_electron_version.sh"

rm -rf "$STAGING_BIN"
mkdir -p "$STAGING_BIN"
if [[ -z "$(ls -A "$STAGING_BIN" 2>/dev/null || true)" ]]; then
  echo "CLI tools not staged. Set ISAT_BIN_DIR to bundle isat_* binaries." > "$STAGING_BIN/README.txt"
fi

BIN_SRC="${ISAT_BIN_DIR:-}"
if [[ -n "${ISAT_CLI_APPDIR:-}" ]]; then
  if [[ ! -d "${ISAT_CLI_APPDIR}/usr/bin" || ! -d "${ISAT_CLI_APPDIR}/usr/lib" ]]; then
    echo "ERROR: invalid ISAT_CLI_APPDIR: ${ISAT_CLI_APPDIR}" >&2
    exit 1
  fi
  BIN_SRC="${ISAT_CLI_APPDIR}/usr/bin"
fi
if [[ -z "$BIN_SRC" && -d "$ROOT/build" ]]; then
  BIN_SRC="$ROOT/build"
fi
if [[ -n "$BIN_SRC" && -d "$BIN_SRC" ]]; then
  echo "[build_sfm_gui] staging CLI from $BIN_SRC"
  shopt -s nullglob
  for f in "$BIN_SRC"/isat "$BIN_SRC"/isat_*; do
    case "$(basename "$f")" in
      isat_sfm_gui|isat_sfm_viewer) continue ;;
    esac
    cp -a "$f" "$STAGING_BIN/"
  done
  for f in "$BIN_SRC"/*.so "$BIN_SRC"/*.so.*; do
    [[ -e "$f" ]] || continue
    cp -a "$f" "$STAGING_BIN/" || true
  done
  shopt -u nullglob
  rm -f "$STAGING_BIN/README.txt"
fi
if [[ -n "${ISAT_CLI_APPDIR:-}" ]]; then
  echo "[build_sfm_gui] staging CLI runtime libraries and data from $ISAT_CLI_APPDIR"
  mkdir -p "$STAGING_BIN/lib"
  cp -a "${ISAT_CLI_APPDIR}/usr/lib/." "$STAGING_BIN/lib/"
  if [[ -d "${ISAT_CLI_APPDIR}/usr/share/InsightAT/data" ]]; then
    cp -a "${ISAT_CLI_APPDIR}/usr/share/InsightAT/data" "$STAGING_BIN/data"
  fi
fi

echo "[build_sfm_gui] npm install (sfm-viewer)"
bash "$ROOT/packaging/electron/npm_ci_with_retry.sh" "$SFM_VIEWER" "sfm-viewer"

echo "[build_sfm_gui] npm install (sfm-gui)"
bash "$ROOT/packaging/electron/npm_ci_with_retry.sh" "$SFM_GUI" "sfm-gui"

echo "[build_sfm_gui] verify Electron runtimes"
(cd "$SFM_VIEWER" && node ../sfm-gui/scripts/ensure-electron.js)
(cd "$SFM_GUI" && node scripts/ensure-electron.js)

echo "[build_sfm_gui] syntax check"
(cd "$SFM_VIEWER" && npm run check)
(cd "$SFM_GUI" && npm run check)

case "$MODE" in
  dir)
    (cd "$SFM_VIEWER" && npm run pack)
    (cd "$SFM_GUI" && npm run pack)
    ;;
  appimage)
    # Build viewer first so the GUI AppImage can embed it.
    (cd "$SFM_VIEWER" && npm run pack)
    (cd "$SFM_GUI" && npm run pack:appimage)
    shopt -s nullglob
    appimages=("$ROOT"/build/sfm-gui/*.AppImage)
    shopt -u nullglob
    if [[ ${#appimages[@]} -ne 1 ]]; then
      echo "Expected exactly one desktop AppImage under $ROOT/build/sfm-gui, found ${#appimages[@]}" >&2
      exit 1
    fi
    bash "$ROOT/packaging/appimage/inject_desktop_apprun.sh" "${appimages[0]}"
    ;;
  win|windows)
    (cd "$SFM_GUI" && npm run pack:win)
    ;;
  *)
    echo "Usage: $0 [dir|appimage|win]" >&2
    exit 2
    ;;
esac

echo "[build_sfm_gui] done → $ROOT/build/sfm-gui"
ls -la "$ROOT/build/sfm-gui" || true
