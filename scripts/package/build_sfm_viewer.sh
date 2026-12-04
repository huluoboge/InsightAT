#!/usr/bin/env bash
# Build the InsightAT SfM Viewer for embedding in the full GUI package.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
SFM_VIEWER="$ROOT/sfm-viewer"
MODE="${1:-dir}"

echo "[build_sfm_viewer] repo=$ROOT mode=$MODE"
chmod +x "$ROOT/scripts/package/sync_electron_version.sh"
"$ROOT/scripts/package/sync_electron_version.sh"
bash "$ROOT/scripts/package/npm_ci_with_retry.sh" "$SFM_VIEWER" "sfm-viewer"
(cd "$SFM_VIEWER" && npm run check)

case "$MODE" in
  dir)
    (cd "$SFM_VIEWER" && npm run pack)
    ;;
  appimage)
    (cd "$SFM_VIEWER" && npm run pack:appimage)
    ;;
  deb)
    (cd "$SFM_VIEWER" && npm run pack:deb)
    ;;
  win|windows)
    (cd "$SFM_VIEWER" && npm run pack:win)
    ;;
  linux-all)
    (cd "$SFM_VIEWER" && bash ../scripts/package/run_electron_builder.sh --linux dir)
    ;;
  win-dir)
    (cd "$SFM_VIEWER" && bash ../scripts/package/run_electron_builder.sh --win dir)
    ;;
  *)
    echo "Usage: $0 [dir|appimage|deb|win|win-dir|linux-all]" >&2
    exit 2
    ;;
esac

echo "[build_sfm_viewer] done → $ROOT/dist/sfm-viewer"
ls -la "$ROOT/dist/sfm-viewer" || true
