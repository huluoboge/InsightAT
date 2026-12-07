#!/usr/bin/env node
/**
 * Embed the separately built Viewer into full GUI packages on Linux and Windows.
 *
 * Packaged Electron GUI binaries cannot load another app via
 * `guiBinary /path/to/sfm-viewer` — that just opens a second GUI window.
 */
'use strict';

const fs = require('fs');
const path = require('path');

function copyDirSync(src, dest) {
  fs.mkdirSync(dest, { recursive: true });
  for (const entry of fs.readdirSync(src, { withFileTypes: true })) {
    const from = path.join(src, entry.name);
    const to = path.join(dest, entry.name);
    if (entry.isDirectory()) copyDirSync(from, to);
    else fs.copyFileSync(from, to);
  }
}

exports.default = async function afterPack(context) {
  const platform = context.electronPlatformName;
  if (platform !== 'linux' && platform !== 'win32') return;

  const appOutDir = context.appOutDir;
  const repoRoot = path.resolve(appOutDir, '..', '..', '..');
  const unpackedDir = platform === 'win32' ? 'win-unpacked' : 'linux-unpacked';
  const viewerUnpacked = path.join(repoRoot, 'dist', 'sfm-viewer', unpackedDir);
  const viewerEmbedded = platform === 'win32'
    ? path.join(appOutDir, 'resources', 'sfm-viewer-app')
    : path.join(appOutDir, 'sfm-viewer-app');
  const wrapper = path.join(appOutDir, 'insightat-sfm-viewer');
  const viewerExecutable = platform === 'win32' ? 'insightat-sfm-viewer.exe' : 'insightat-sfm-viewer';

  if (fs.existsSync(viewerUnpacked) && fs.existsSync(path.join(viewerUnpacked, viewerExecutable))) {
    if (fs.existsSync(viewerEmbedded)) {
      fs.rmSync(viewerEmbedded, { recursive: true, force: true });
    }
    copyDirSync(viewerUnpacked, viewerEmbedded);
    if (platform === 'linux') {
      const script = `#!/bin/bash
HERE="$(dirname "$(readlink -f "$0")")"
exec "$HERE/sfm-viewer-app/insightat-sfm-viewer" --no-sandbox "$@"
`;
      fs.writeFileSync(wrapper, script, { mode: 0o755 });
    }
    console.log('[after-pack] bundled viewer →', viewerEmbedded);
  } else {
    throw new Error(`[after-pack] viewer build missing: ${path.join(viewerUnpacked, viewerExecutable)}`);
  }
};
