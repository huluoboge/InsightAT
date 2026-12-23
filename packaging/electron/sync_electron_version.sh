#!/usr/bin/env bash
# Sync sfm-gui / sfm-viewer package.json version from the repo-root VERSION file.
# Intended to run before electron-builder so release assets match the project version.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
exec node "${ROOT}/packaging/electron/sync_electron_version.js"
