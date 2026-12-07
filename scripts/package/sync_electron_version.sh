#!/usr/bin/env bash
# Sync sfm-gui / sfm-viewer package.json version from the repo-root VERSION file.
# Intended to run before electron-builder so release assets match the project version.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
VERSION_FILE="${ROOT}/VERSION"

[[ -f "${VERSION_FILE}" ]] || {
  echo "ERROR: VERSION file not found: ${VERSION_FILE}" >&2
  exit 1
}

VERSION="$(tr -d '[:space:]' < "${VERSION_FILE}")"
[[ -n "${VERSION}" ]] || {
  echo "ERROR: VERSION file is empty" >&2
  exit 1
}
if [[ ! "${VERSION}" =~ ^[0-9]+\.[0-9]+\.[0-9]+([.-].+)?$ ]]; then
  echo "ERROR: VERSION looks invalid: '${VERSION}'" >&2
  exit 1
fi

if [[ -n "${INSIGHTAT_RELEASE_TAG:-}" && "$INSIGHTAT_RELEASE_TAG" != "v$VERSION" ]]; then
  echo "Release tag '$INSIGHTAT_RELEASE_TAG' must match VERSION ('$VERSION') as 'v$VERSION'." >&2
  exit 1
fi

sync_one() {
  local pkg_json="$1"
  local pkg_lock="$2"
  [[ -f "${pkg_json}" ]] || {
    echo "ERROR: missing ${pkg_json}" >&2
    exit 1
  }
  [[ -f "${pkg_lock}" ]] || {
    echo "ERROR: missing ${pkg_lock}" >&2
    exit 1
  }
  node -e '
const fs = require("fs");
const packagePath = process.argv[1];
const lockPath = process.argv[2];
const version = process.argv[3];
const pkg = JSON.parse(fs.readFileSync(packagePath, "utf8"));
const lock = JSON.parse(fs.readFileSync(lockPath, "utf8"));
const previous = pkg.version;
let packageChanged = false;
if (pkg.version !== version) {
  pkg.version = version;
  fs.writeFileSync(packagePath, `${JSON.stringify(pkg, null, 2)}\n`);
  packageChanged = true;
}
if (lock.version !== version) lock.version = version;
if (lock.packages && lock.packages[""] && lock.packages[""].version !== version) {
  lock.packages[""].version = version;
}
fs.writeFileSync(lockPath, `${JSON.stringify(lock, null, 2)}\n`);
console.log(packageChanged
  ? `[sync_electron_version] ${packagePath}: ${previous} -> ${version}`
  : `[sync_electron_version] ${packagePath}: already ${version}`);
' "${pkg_json}" "${pkg_lock}" "${VERSION}"
}

sync_one "${ROOT}/sfm-gui/package.json" "${ROOT}/sfm-gui/package-lock.json"
sync_one "${ROOT}/sfm-viewer/package.json" "${ROOT}/sfm-viewer/package-lock.json"
echo "[sync_electron_version] using VERSION=${VERSION}"
