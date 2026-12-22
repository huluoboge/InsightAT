#!/usr/bin/env bash
# Create root-level executable launchers for the packaged Electron apps.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
OUTPUT_DIR="${ROOT}/build"
mkdir -p "$OUTPUT_DIR"
rm -f "${OUTPUT_DIR}/insightat-sfm-gui" "${OUTPUT_DIR}/insightat-sfm-viewer"

cat > "${OUTPUT_DIR}/isat_sfm_gui" <<'LAUNCHER'
#!/usr/bin/env bash
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
APP="${HERE}/sfm-gui/linux-unpacked/isat_sfm_gui"
if [[ ! -x "$APP" ]]; then
  echo "GUI app not found. Build it first with: ./build.sh gui" >&2
  exit 1
fi
exec "$APP" --no-sandbox "$@"
LAUNCHER

cat > "${OUTPUT_DIR}/isat_sfm_viewer" <<'LAUNCHER'
#!/usr/bin/env bash
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
APP="${HERE}/sfm-viewer/linux-unpacked/isat_sfm_viewer"
if [[ ! -x "$APP" ]]; then
  echo "Viewer app not found. Build it first with: ./build.sh gui" >&2
  exit 1
fi
exec "$APP" --no-sandbox "$@"
LAUNCHER

chmod +x "${OUTPUT_DIR}/isat_sfm_gui" "${OUTPUT_DIR}/isat_sfm_viewer"
printf 'GUI launcher:    %s\n' "${OUTPUT_DIR}/isat_sfm_gui"
printf 'Viewer launcher: %s\n' "${OUTPUT_DIR}/isat_sfm_viewer"
