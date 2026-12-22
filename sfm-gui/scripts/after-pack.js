#!/usr/bin/env node
/**
 * After electron-builder stages the GUI:
 * If the unpacked Viewer exists, embed it as sfm-viewer-app/.
 * Linux also writes a wrapper `isat_sfm_viewer` next to the GUI binary.
 * Windows keeps the Viewer executable inside sfm-viewer-app/ so Electron
 * runtime files do not collide with the GUI.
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

function repoRootFromContext(context) {
  if (context.packager && context.packager.projectDir) {
    return path.resolve(context.packager.projectDir, '..');
  }
  return path.resolve(context.appOutDir, '..', '..', '..');
}

exports.default = async function afterPack(context) {
  const platform = context.electronPlatformName;
  if (platform !== 'linux' && platform !== 'win32') return;

  const appOutDir = context.appOutDir;
  const repoRoot = repoRootFromContext(context);
  const unpackedName = platform === 'win32' ? 'win-unpacked' : 'linux-unpacked';
  const viewerExeName = platform === 'win32' ? 'isat_sfm_viewer.exe' : 'isat_sfm_viewer';
  const viewerUnpacked = path.join(repoRoot, 'build', 'sfm-viewer', unpackedName);
  const viewerEmbedded = path.join(appOutDir, 'sfm-viewer-app');

  if (fs.existsSync(viewerUnpacked) && fs.existsSync(path.join(viewerUnpacked, viewerExeName))) {
    if (fs.existsSync(viewerEmbedded)) {
      fs.rmSync(viewerEmbedded, { recursive: true, force: true });
    }
    copyDirSync(viewerUnpacked, viewerEmbedded);
    console.log('[after-pack] bundled viewer →', viewerEmbedded);

    if (platform === 'linux') {
      const wrapper = path.join(appOutDir, 'isat_sfm_viewer');
      const script = `#!/bin/bash
HERE="$(dirname "$(readlink -f "$0")")"
exec "$HERE/sfm-viewer-app/isat_sfm_viewer" --no-sandbox "$@"
`;
      fs.writeFileSync(wrapper, script, { mode: 0o755 });
    } else {
      const launcher = path.join(appOutDir, 'isat_sfm_viewer.cmd');
      const script = `@echo off
"%~dp0sfm-viewer-app\\isat_sfm_viewer.exe" --no-sandbox %*
`;
      fs.writeFileSync(launcher, script);
    }
  } else {
    console.warn(
      `[after-pack] build/sfm-viewer/${unpackedName} missing; View Reconstruction needs a bundled viewer`
    );
  }
};
