#!/usr/bin/env bash
# Hash the Windows desktop zip and split it when it exceeds GitHub Releases'
# 2 GiB per-asset limit. Split parts are named <zip>.001, <zip>.002, ...
set -euo pipefail

OUTPUT_DIR="${1:-${OUTPUT_DIR:-build/packages/windows}}"
MAX_ASSET_BYTES="${MAX_ASSET_BYTES:-2147483647}"
SPLIT_BYTES="${SPLIT_BYTES:-1900M}"

cd "${OUTPUT_DIR}"

mapfile -t zips < <(find . -maxdepth 1 -type f -name 'InsightAT-desktop-*-windows-x64.zip' | sed 's|^\./||' | sort)
if [[ "${#zips[@]}" -ne 1 ]]; then
  echo "Expected exactly one Windows desktop zip in ${OUTPUT_DIR}, found ${#zips[@]}" >&2
  exit 1
fi

zip="${zips[0]}"
sha256sum "${zip}" > "${zip}.sha256"
sha256sum "${zip}" > SHA256SUMS

size="$(stat -c '%s' "${zip}")"
echo "Windows zip ${zip}: ${size} bytes"

rm -f "${zip}".[0-9][0-9][0-9] "${zip}".[0-9][0-9][0-9].sha256

if (( size > MAX_ASSET_BYTES )); then
  echo "Zip exceeds GitHub Releases 2 GiB asset limit; splitting into ${SPLIT_BYTES} parts"
  split -b "${SPLIT_BYTES}" -d -a 3 --numeric-suffixes=1 "${zip}" "${zip}."
  : > SHA256SUMS
  for part in "${zip}".[0-9][0-9][0-9]; do
    sha256sum "${part}" >> SHA256SUMS
    sha256sum "${part}" > "${part}.sha256"
  done
  # Keep the original zip and its checksum out of the upload set; users reassemble the parts.
  rm -f "${zip}" "${zip}.sha256"
fi

find . -maxdepth 1 -type f -print
