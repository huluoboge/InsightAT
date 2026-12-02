#!/usr/bin/env bash
# Package InsightAT SfM GUI (+ embedded sfm-viewer sources) for Linux / Windows.
# Optional: set ISAT_BIN_DIR to a directory containing isat_* binaries to bundle them.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
SFM_GUI="$ROOT/sfm-gui"
SFM_VIEWER="$ROOT/sfm-viewer"
STAGING_BIN="$ROOT/staging/bin"
MODE="${1:-dir}"

echo "[build_sfm_gui] repo=$ROOT mode=$MODE"
chmod +x "$ROOT/scripts/package/sync_electron_version.sh"
"$ROOT/scripts/package/sync_electron_version.sh"

mkdir -p "$STAGING_BIN"
if [[ -z "$(ls -A "$STAGING_BIN" 2>/dev/null || true)" ]]; then
  echo "CLI tools not staged. Set ISAT_BIN_DIR to bundle isat_* binaries." > "$STAGING_BIN/README.txt"
fi

BIN_SRC="${ISAT_BIN_DIR:-}"
if [[ -z "$BIN_SRC" && -d "$ROOT/build" ]]; then
  BIN_SRC="$ROOT/build"
fi
if [[ -n "$BIN_SRC" && -d "$BIN_SRC" ]]; then
  echo "[build_sfm_gui] staging CLI from $BIN_SRC"
  shopt -s nullglob
  for f in "$BIN_SRC"/isat_*; do
    cp -a "$f" "$STAGING_BIN/"
  done
  for f in "$BIN_SRC"/*.so "$BIN_SRC"/*.so.*; do
    [[ -e "$f" ]] || continue
    cp -a "$f" "$STAGING_BIN/" || true
  done
  shopt -u nullglob
  rm -f "$STAGING_BIN/README.txt"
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
    # Viewer unpacked binary is bundled into the GUI AppImage when present.
    "$ROOT/scripts/package/build_sfm_viewer.sh" dir || true
    (cd "$SFM_GUI" && npm run pack:appimage)
    ;;
  deb)
    "$ROOT/scripts/package/build_sfm_viewer.sh" dir || true
    (cd "$SFM_GUI" && npm run pack:deb)
    ;;
  win|windows)
    (cd "$SFM_GUI" && npm run pack:win)
    ;;
  linux-all)
    # Pack viewer first so GUI afterPack can embed /opt/insightat/insightat-sfm-viewer.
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
