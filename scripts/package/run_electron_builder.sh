#!/usr/bin/env bash
# Retry electron-builder packaging after transient download or filesystem errors.
set -euo pipefail

if [[ $# -eq 0 ]]; then
  echo "Usage: $0 <electron-builder arguments...>" >&2
  exit 2
fi

MAX_ATTEMPTS="${ELECTRON_BUILDER_MAX_ATTEMPTS:-3}"
if ! [[ "$MAX_ATTEMPTS" =~ ^[1-9][0-9]*$ ]]; then
  echo "ELECTRON_BUILDER_MAX_ATTEMPTS must be a positive integer, got: $MAX_ATTEMPTS" >&2
  exit 2
fi

for ((attempt = 1; attempt <= MAX_ATTEMPTS; attempt++)); do
  echo "[electron-builder] attempt $attempt/$MAX_ATTEMPTS"
  if npx electron-builder --config electron-builder.config.cjs "$@"; then
    exit 0
  fi

  if ((attempt < MAX_ATTEMPTS)); then
    sleep "$((attempt * 2))"
  fi
done

echo "[electron-builder] packaging failed after $MAX_ATTEMPTS attempts." >&2
exit 1
