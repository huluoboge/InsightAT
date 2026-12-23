#!/usr/bin/env bash
# Install a locked Electron app dependency tree, retrying transient network
# failures and switching to the configured Electron mirror after the first try.
set -euo pipefail

if [[ $# -ne 2 ]]; then
  echo "Usage: $0 <package-directory> <label>" >&2
  exit 2
fi

PACKAGE_DIR="$1"
LABEL="$2"
MAX_ATTEMPTS="${NPM_CI_MAX_ATTEMPTS:-3}"
ELECTRON_MIRROR_FALLBACK="${ELECTRON_MIRROR_FALLBACK:-https://npmmirror.com/mirrors/electron/}"
ORIGINAL_ELECTRON_MIRROR="${ELECTRON_MIRROR:-${npm_config_electron_mirror:-}}"

if ! [[ "$MAX_ATTEMPTS" =~ ^[1-9][0-9]*$ ]]; then
  echo "NPM_CI_MAX_ATTEMPTS must be a positive integer, got: $MAX_ATTEMPTS" >&2
  exit 2
fi

# Electron's downloader does not use the desktop's proxy setting automatically.
# Respect explicit proxy variables, or use GNOME's configured HTTP proxy when
# it is actually listening locally.
if [[ -z "${HTTPS_PROXY:-}${https_proxy:-}${HTTP_PROXY:-}${http_proxy:-}" ]] && command -v gsettings >/dev/null 2>&1; then
  proxy_mode="$(gsettings get org.gnome.system.proxy mode 2>/dev/null || true)"
  if [[ "$proxy_mode" == "'manual'" ]]; then
    proxy_host="$(gsettings get org.gnome.system.proxy.https host 2>/dev/null || true)"
    proxy_port="$(gsettings get org.gnome.system.proxy.https port 2>/dev/null || true)"
    proxy_host="${proxy_host#\'}"
    proxy_host="${proxy_host%\'}"
    proxy_port="${proxy_port#\'}"
    proxy_port="${proxy_port%\'}"
    if [[ -z "$proxy_host" ]]; then
      proxy_host="$(gsettings get org.gnome.system.proxy.http host 2>/dev/null || true)"
      proxy_port="$(gsettings get org.gnome.system.proxy.http port 2>/dev/null || true)"
      proxy_host="${proxy_host#\'}"
      proxy_host="${proxy_host%\'}"
      proxy_port="${proxy_port#\'}"
      proxy_port="${proxy_port%\'}"
    fi
    if [[ -n "$proxy_host" && "$proxy_port" =~ ^[0-9]+$ ]] && (exec 3<>"/dev/tcp/$proxy_host/$proxy_port") 2>/dev/null; then
      export HTTP_PROXY="http://$proxy_host:$proxy_port"
      export HTTPS_PROXY="$HTTP_PROXY"
      echo "[$LABEL] using the active desktop proxy at $proxy_host:$proxy_port"
    fi
  fi
fi

electron_proxy="${HTTPS_PROXY:-${https_proxy:-${HTTP_PROXY:-${http_proxy:-}}}}"
if [[ -n "$electron_proxy" ]]; then
  export ELECTRON_GET_USE_PROXY="${ELECTRON_GET_USE_PROXY:-1}"
  export GLOBAL_AGENT_HTTPS_PROXY="${GLOBAL_AGENT_HTTPS_PROXY:-$electron_proxy}"
fi

for ((attempt = 1; attempt <= MAX_ATTEMPTS; attempt++)); do
  if ((attempt == 1)); then
    echo "[$LABEL] npm ci (attempt $attempt/$MAX_ATTEMPTS)"
  else
    if [[ -z "$ORIGINAL_ELECTRON_MIRROR" && -n "$ELECTRON_MIRROR_FALLBACK" ]]; then
      export ELECTRON_MIRROR="$ELECTRON_MIRROR_FALLBACK"
      export npm_config_electron_mirror="$ELECTRON_MIRROR_FALLBACK"
    fi
    echo "[$LABEL] npm ci retry $attempt/$MAX_ATTEMPTS${ELECTRON_MIRROR:+ using Electron mirror $ELECTRON_MIRROR}"
    sleep "$((attempt - 1))"
  fi

  if (cd "$PACKAGE_DIR" && npm ci \
      --fetch-retries=5 \
      --fetch-retry-mintimeout=20000 \
      --fetch-retry-maxtimeout=120000 \
      --fetch-timeout=300000); then
    exit 0
  fi
done

echo "[$LABEL] dependency installation failed after $MAX_ATTEMPTS attempts." >&2
echo "[$LABEL] Check registry access and proxy settings, or set ELECTRON_MIRROR to a reachable Electron mirror." >&2
exit 1
