#!/usr/bin/env bash
# Build the Viewer for local embedding or as a Windows zip.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
SFM_VIEWER="$ROOT/sfm-viewer"
MODE="${1:-dir}"

echo "[build_sfm_viewer] repo=$ROOT mode=$MODE"
chmod +x "$ROOT/packaging/electron/sync_electron_version.sh"
"$ROOT/packaging/electron/sync_electron_version.sh"
bash "$ROOT/packaging/electron/npm_ci_with_retry.sh" "$SFM_VIEWER" "sfm-viewer"
(cd "$SFM_VIEWER" && node ../sfm-gui/scripts/ensure-electron.js)
(cd "$SFM_VIEWER" && npm run check)

case "$MODE" in
  dir)
    (cd "$SFM_VIEWER" && npm run pack)
    ;;
  win|windows)
    (cd "$SFM_VIEWER" && npm run pack:win)
    ;;
  *)
    echo "Usage: $0 [dir|win]" >&2
    exit 2
    ;;
esac

echo "[build_sfm_viewer] done → $ROOT/build/sfm-viewer"
ls -la "$ROOT/build/sfm-viewer" || true
