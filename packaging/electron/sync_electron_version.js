#!/usr/bin/env node
// Sync sfm-gui / sfm-viewer package.json version from the repo-root VERSION file.
'use strict';

const fs = require('fs');
const path = require('path');

const root = path.resolve(__dirname, '..', '..');
const versionFile = path.join(root, 'VERSION');

function fail(message) {
  console.error(message);
  process.exit(1);
}

if (!fs.existsSync(versionFile)) {
  fail(`ERROR: VERSION file not found: ${versionFile}`);
}

const version = fs.readFileSync(versionFile, 'utf8').trim();
if (!version) {
  fail('ERROR: VERSION file is empty');
}
if (!/^[0-9]+\.[0-9]+\.[0-9]+([.-].+)?$/.test(version)) {
  fail(`ERROR: VERSION looks invalid: '${version}'`);
}

const releaseTag = process.env.INSIGHTAT_RELEASE_TAG || '';
if (releaseTag && releaseTag !== `v${version}`) {
  fail(`Release tag '${releaseTag}' must match VERSION ('${version}') as 'v${version}'.`);
}

function syncOne(app) {
  const packagePath = path.join(root, app, 'package.json');
  const lockPath = path.join(root, app, 'package-lock.json');
  if (!fs.existsSync(packagePath)) fail(`ERROR: missing ${packagePath}`);
  if (!fs.existsSync(lockPath)) fail(`ERROR: missing ${lockPath}`);

  const pkg = JSON.parse(fs.readFileSync(packagePath, 'utf8'));
  const lock = JSON.parse(fs.readFileSync(lockPath, 'utf8'));
  const previous = pkg.version;
  let packageChanged = false;

  if (pkg.version !== version) {
    pkg.version = version;
    fs.writeFileSync(packagePath, `${JSON.stringify(pkg, null, 2)}\n`);
    packageChanged = true;
  }
  if (lock.version !== version) lock.version = version;
  const lockRoot = lock.packages && lock.packages[''];
  if (lockRoot && lockRoot.version !== version) {
    lockRoot.version = version;
  }
  fs.writeFileSync(lockPath, `${JSON.stringify(lock, null, 2)}\n`);
  console.log(
    packageChanged
      ? `[sync_electron_version] ${packagePath}: ${previous} -> ${version}`
      : `[sync_electron_version] ${packagePath}: already ${version}`
  );
}

syncOne('sfm-gui');
syncOne('sfm-viewer');
console.log(`[sync_electron_version] using VERSION=${version}`);
