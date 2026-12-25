'use strict';

const { app, BrowserWindow, dialog, ipcMain, Menu } = require('electron');
const path = require('path');
const fs = require('fs');
const crypto = require('crypto');
const { spawn } = require('child_process');
const { Worker } = require('worker_threads');
const { loadColmapDirectory, detectFormat } = require('./lib/colmap_loader');
const {
  emptySession,
  isSessionPath,
  withProjectExt,
  loadSession,
  saveSession,
  parseGcpCsv,
  importProjectGcps,
  applyTrackOverlay
} = require('./lib/edit_session');

let mainWindow = null;
let galleryWindow = null;
let gcpEditorWindow = null;
let helpWindow = null;
let currentRoot = null;
let imagesRoot = null;
let initialPath = null;
let launchOptions = {
  sparse: null,
  session: null,
  images: null,
  cliDir: null,
  workDir: null
};
let editSession = emptySession();
let sessionPath = null;
let lastGalleryTrack = null;
let lastGcpEditorState = null;
let modelWorker = null;
let workerRequestId = 0;
const workerRequests = new Map();
let cliChild = null;

function startModelWorker() {
  if (modelWorker) {
    modelWorker.terminate();
    modelWorker = null;
    for (const pending of workerRequests.values()) pending.reject(new Error('Model load was replaced'));
    workerRequests.clear();
  }
  const worker = new Worker(path.join(__dirname, 'lib', 'colmap_worker.js'));
  modelWorker = worker;
  worker.on('message', (message) => {
    if (modelWorker !== worker) return;
    const pending = workerRequests.get(message.id);
    if (!pending) return;
    if (message.progress) {
      if (pending.onProgress) pending.onProgress(message.progress);
      return;
    }
    workerRequests.delete(message.id);
    if (message.ok) pending.resolve(message);
    else pending.reject(new Error(message.error || 'COLMAP loader failed'));
  });
  worker.on('error', (error) => {
    if (modelWorker !== worker) return;
    for (const pending of workerRequests.values()) pending.reject(error);
    workerRequests.clear();
  });
  worker.on('exit', (code) => {
    if (modelWorker !== worker || code === 0) return;
    const error = new Error(`COLMAP loader worker exited (${code})`);
    for (const pending of workerRequests.values()) pending.reject(error);
    workerRequests.clear();
    modelWorker = null;
  });
}

function workerRequest(type, payload, onProgress = null) {
  if (!modelWorker) startModelWorker();
  const id = ++workerRequestId;
  return new Promise((resolve, reject) => {
    workerRequests.set(id, { resolve, reject, onProgress });
    modelWorker.postMessage({ id, type, ...payload });
  });
}

function textCacheDirectory(sourceDir) {
  const names = ['cameras.txt', 'images.txt', 'points3D.txt'];
  const hash = crypto.createHash('sha256').update(path.resolve(sourceDir));
  for (const name of names) {
    const filePath = path.join(sourceDir, name);
    const stat = fs.statSync(filePath);
    hash.update(`${name}:${stat.size}:${stat.mtimeMs};`);
  }
  return path.join(app.getPath('userData'), 'model-cache', hash.digest('hex'));
}

function parseLaunchArgs() {
  const args = process.argv.slice(1);
  const options = { sparse: null, session: null, images: null, cliDir: null, workDir: null };
  const positional = [];
  for (let i = 0; i < args.length; i++) {
    const a = args[i];
    if (!a || a === '--') continue;
    if (a === '--images' || a === '--session' || a === '--project' || a === '--cli-dir' || a === '--work') {
      const value = args[++i];
      if (!value) continue;
      if (a === '--images') options.images = path.resolve(value);
      if (a === '--session' || a === '--project') options.session = path.resolve(value);
      if (a === '--cli-dir') options.cliDir = path.resolve(value);
      if (a === '--work') options.workDir = path.resolve(value);
      continue;
    }
    if (a.startsWith('-')) continue;
    if (a.endsWith('electron') || a.includes(`${path.sep}electron`)) continue;
    try {
      const resolved = path.resolve(a);
      if (!fs.existsSync(resolved)) continue;
      if (fs.existsSync(path.join(resolved, 'package.json'))) {
        try {
          const pkg = JSON.parse(fs.readFileSync(path.join(resolved, 'package.json'), 'utf8'));
          if (pkg.name === 'insightat-sfm-viewer') continue;
        } catch (_) {
          /* ignore */
        }
      }
      positional.push(resolved);
    } catch (_) {
      /* ignore */
    }
  }
  for (const c of positional) {
    if (isSessionPath(c) && fs.existsSync(c)) {
      options.session = options.session || c;
      continue;
    }
    if (detectFormat(c)) {
      options.sparse = c;
      break;
    }
  }
  if (!options.sparse && positional.length) options.sparse = positional[positional.length - 1];
  return options;
}

function preferredHelpLang() {
  const locale = String(app.getLocale() || '').toLowerCase();
  return locale.startsWith('zh') ? 'zh' : 'en';
}

function resolveHelpPath(lang) {
  const names = lang === 'zh' ? ['viewer.zh.html', 'viewer.html'] : ['viewer.html', 'viewer.zh.html'];
  const dirs = [
    path.join(__dirname, '..', 'help'),
    path.join(process.resourcesPath || '', 'help'),
    path.join(__dirname, '..', '..', 'docs', 'help')
  ];
  for (const name of names) {
    for (const dir of dirs) {
      const filePath = path.join(dir, name);
      if (filePath && fs.existsSync(filePath)) return filePath;
    }
  }
  return '';
}

function openHelpWindow() {
  const helpPath = resolveHelpPath(preferredHelpLang());
  if (!helpPath) {
    dialog.showErrorBox('Viewer Help', 'Help file not found.');
    return null;
  }
  if (helpWindow && !helpWindow.isDestroyed()) {
    if (helpWindow.isMinimized()) helpWindow.restore();
    helpWindow.show();
    helpWindow.focus();
    return helpWindow;
  }
  helpWindow = new BrowserWindow({
    width: 860,
    height: 900,
    minWidth: 640,
    minHeight: 520,
    title: 'InsightAT Viewer Help',
    backgroundColor: '#ffffff',
    autoHideMenuBar: true,
    webPreferences: {
      contextIsolation: true,
      nodeIntegration: false
    }
  });
  helpWindow.setMenuBarVisibility(false);
  helpWindow.loadFile(helpPath);
  helpWindow.on('closed', () => {
    helpWindow = null;
  });
  return helpWindow;
}

function createWindow() {
  mainWindow = new BrowserWindow({
    width: 1480,
    height: 900,
    minWidth: 1100,
    minHeight: 700,
    title: 'InsightAT SfM Viewer',
    backgroundColor: '#1a1d23',
    autoHideMenuBar: true,
    webPreferences: {
      preload: path.join(__dirname, 'preload.js'),
      contextIsolation: true,
      nodeIntegration: false
    }
  });
  mainWindow.setMenuBarVisibility(false);
  mainWindow.loadFile(path.join(__dirname, 'index.html'));
  mainWindow.webContents.on('console-message', (_e, level, message) => {
    if (level >= 2) console.error('[renderer]', message);
  });
  mainWindow.on('closed', () => {
    mainWindow = null;
    if (galleryWindow && !galleryWindow.isDestroyed()) galleryWindow.close();
    if (gcpEditorWindow && !gcpEditorWindow.isDestroyed()) gcpEditorWindow.close();
    if (helpWindow && !helpWindow.isDestroyed()) helpWindow.close();
  });
}

function createGalleryWindow() {
  if (galleryWindow && !galleryWindow.isDestroyed()) {
    if (galleryWindow.isMinimized()) galleryWindow.restore();
    galleryWindow.show();
    galleryWindow.focus();
    return galleryWindow;
  }
  galleryWindow = new BrowserWindow({
    width: 1100,
    height: 820,
    minWidth: 720,
    minHeight: 520,
    title: 'Track Observations',
    backgroundColor: '#12151a',
    autoHideMenuBar: true,
    webPreferences: {
      preload: path.join(__dirname, 'preload.js'),
      contextIsolation: true,
      nodeIntegration: false
    }
  });
  galleryWindow.setMenuBarVisibility(false);
  galleryWindow.loadFile(path.join(__dirname, 'track_gallery.html'));
  galleryWindow.on('closed', () => {
    galleryWindow = null;
  });
  galleryWindow.webContents.on('did-finish-load', () => {
    if (lastGalleryTrack) {
      galleryWindow.webContents.send('gallery:track', lastGalleryTrack);
    }
  });
  return galleryWindow;
}

function createGcpEditorWindow() {
  if (gcpEditorWindow && !gcpEditorWindow.isDestroyed()) {
    if (gcpEditorWindow.isMinimized()) gcpEditorWindow.restore();
    gcpEditorWindow.show();
    gcpEditorWindow.focus();
    return gcpEditorWindow;
  }
  gcpEditorWindow = new BrowserWindow({
    width: 1280,
    height: 860,
    minWidth: 860,
    minHeight: 560,
    title: 'Control Point Editor',
    backgroundColor: '#12151a',
    autoHideMenuBar: true,
    webPreferences: {
      preload: path.join(__dirname, 'preload.js'),
      contextIsolation: true,
      nodeIntegration: false
    }
  });
  gcpEditorWindow.setMenuBarVisibility(false);
  gcpEditorWindow.loadFile(path.join(__dirname, 'gcp_editor.html'));
  gcpEditorWindow.on('closed', () => {
    gcpEditorWindow = null;
  });
  gcpEditorWindow.webContents.on('did-finish-load', () => {
    if (lastGcpEditorState) {
      gcpEditorWindow.webContents.send('gcpEditor:state', lastGcpEditorState);
    }
  });
  return gcpEditorWindow;
}

function dialogParent() {
  return BrowserWindow.getFocusedWindow() || mainWindow;
}

function sendToWindows(channel, payload) {
  for (const win of [mainWindow, galleryWindow, gcpEditorWindow]) {
    if (win && !win.isDestroyed()) win.webContents.send(channel, payload);
  }
}

function enrichCameras(cameras) {
  return (cameras || []).map((cam) => {
    const resolved = resolveImagePath(cam.name);
    return { ...cam, url: resolved ? `file://${resolved}` : null };
  });
}

function enrichTrackPayload(payload) {
  if (!payload || !Array.isArray(payload.observations)) return payload;
  const observations = payload.observations.map((o) => {
    const resolved = resolveImagePath(o.name);
    return {
      ...o,
      url: resolved ? `file://${resolved}` : null
    };
  });
  return { ...payload, observations };
}

function imageSearchRoots(sparseRoot) {
  const roots = [];
  if (imagesRoot) roots.push(imagesRoot);
  if (launchOptions.workDir) {
    roots.push(launchOptions.workDir);
    roots.push(path.join(launchOptions.workDir, 'images'));
  }
  if (!sparseRoot) return roots.map((p) => path.resolve(p));
  roots.push(sparseRoot);
  roots.push(path.join(sparseRoot, '..'));
  roots.push(path.join(sparseRoot, '../..'));
  roots.push(path.join(sparseRoot, '../../images'));
  roots.push(path.join(sparseRoot, '../../../images'));
  roots.push(path.join(sparseRoot, '../images'));
  roots.push(path.join(sparseRoot, '../../../..', 'images'));
  return roots.map((p) => path.resolve(p));
}

function resolveImagePath(name) {
  if (!name) return null;
  if (path.isAbsolute(name) && fs.existsSync(name)) return name;
  for (const root of imageSearchRoots(currentRoot)) {
    const candidate = path.join(root, name);
    if (fs.existsSync(candidate)) return candidate;
    const base = path.basename(name);
    const alt = path.join(root, base);
    if (fs.existsSync(alt)) return alt;
  }
  return null;
}

function findCliBinary() {
  const names = process.platform === 'win32' ? ['isat_edit.exe', 'isat_edit'] : ['isat_edit'];
  const dirs = [];
  if (launchOptions.cliDir) dirs.push(launchOptions.cliDir);
  if (process.env.ISAT_BIN_DIR) dirs.push(process.env.ISAT_BIN_DIR);
  dirs.push(path.resolve(__dirname, '..', '..', 'build'));
  if (process.env.PATH) dirs.push(...String(process.env.PATH).split(path.delimiter));
  dirs.push('/usr/bin', '/usr/local/bin');
  for (const dir of dirs) {
    if (!dir) continue;
    for (const name of names) {
      const candidate = path.join(dir, name);
      if (fs.existsSync(candidate)) return candidate;
    }
  }
  return '';
}

function parseEvents(text) {
  const events = [];
  for (const line of String(text).split(/\r?\n/)) {
    const prefix = 'ISAT_EVENT ';
    const idx = line.indexOf(prefix);
    if (idx < 0) continue;
    try {
      events.push(JSON.parse(line.slice(idx + prefix.length)));
    } catch (_) {
      /* ignore malformed */
    }
  }
  return events;
}

ipcMain.handle('viewer:getInitialPath', async () => initialPath);
ipcMain.handle('viewer:getLaunchOptions', async () => launchOptions);
ipcMain.handle('viewer:openHelp', async () => Boolean(openHelpWindow()));
ipcMain.handle('viewer:getImagesRoot', async () => imagesRoot);

ipcMain.handle('viewer:openDirectory', async () => {
  const result = await dialog.showOpenDialog(mainWindow, {
    title: 'Open COLMAP sparse model directory',
    properties: ['openDirectory']
  });
  if (result.canceled || !result.filePaths.length) return null;
  return result.filePaths[0];
});

ipcMain.handle('viewer:chooseImagesRoot', async () => {
  const result = await dialog.showOpenDialog(mainWindow, {
    title: 'Choose images directory',
    defaultPath: imagesRoot || currentRoot || undefined,
    properties: ['openDirectory']
  });
  if (result.canceled || !result.filePaths.length) return imagesRoot;
  imagesRoot = result.filePaths[0];
  if (editSession) editSession.images_dir = imagesRoot;
  return imagesRoot;
});

ipcMain.handle('viewer:clearImagesRoot', async () => {
  imagesRoot = null;
  return null;
});

ipcMain.handle('viewer:load', async (event, dir) => {
  try {
    let session = editSession;
    let target = dir || initialPath;
    if (target && isSessionPath(target)) {
      session = loadSession(target);
      sessionPath = target;
      target = session.result_sparse_dir && detectFormat(session.result_sparse_dir)
        ? session.result_sparse_dir
        : session.sparse_dir;
      if (session.images_dir) imagesRoot = session.images_dir;
    }
    if (!target) {
      return { ok: false, error: 'No reconstruction directory specified.' };
    }
    if (!detectFormat(target)) {
      return { ok: false, error: `Not a COLMAP sparse model: ${target}` };
    }
    let scene;
    const format = detectFormat(target).format;
    if (format === 'binary' || format === 'text') {
      startModelWorker();
      const cacheDir = format === 'text' ? textCacheDirectory(target) : null;
      const loaded = await workerRequest('load', { dir: target, format, cacheDir }, (progress) => {
        if (!event.sender.isDestroyed()) event.sender.send('viewer:loadProgress', progress);
      });
      scene = loaded.scene;
      if (format === 'text') scene.format = 'text (cached as binary)';
    } else {
      scene = loadColmapDirectory(target);
    }
    currentRoot = scene.root;
    const resolvedTarget = path.resolve(target);
    const sessionSparse = editSession.sparse_dir ? path.resolve(editSession.sparse_dir) : '';
    const sessionResult = editSession.result_sparse_dir ? path.resolve(editSession.result_sparse_dir) : '';
    const sameSessionModel =
      sessionPath && (resolvedTarget === sessionSparse || resolvedTarget === sessionResult);
    if (!sessionPath && !(dir && isSessionPath(dir))) {
      editSession = emptySession(currentRoot, imagesRoot);
    } else if (sessionPath && !sameSessionModel && !(dir && isSessionPath(dir))) {
      editSession = emptySession(currentRoot, imagesRoot);
      sessionPath = null;
    } else {
      editSession = session;
      editSession.sparse_dir = editSession.sparse_dir || currentRoot;
    }
    if (imagesRoot) editSession.images_dir = imagesRoot;
    return { ok: true, scene, imagesRoot, session: editSession, sessionPath };
  } catch (err) {
    return { ok: false, error: err.message || String(err) };
  }
});

ipcMain.handle('viewer:getTrack', async (_event, index) => {
  const result = await workerRequest('track', { index });
  const pointId = index + 1;
  return applyTrackOverlay(editSession, index, pointId, result.track);
});

ipcMain.handle('viewer:resolveImage', async (_event, name) => {
  const resolved = resolveImagePath(name);
  if (!resolved) return null;
  return `file://${resolved}`;
});

ipcMain.handle('edit:getSession', async () => ({ session: editSession, sessionPath }));

ipcMain.handle('edit:setSession', async (_event, session) => {
  editSession = session;
  if (sessionPath) {
    try {
      editSession = saveSession(sessionPath, editSession);
    } catch (_) {
      /* keep in-memory session if the path is not writable */
    }
  }
  return editSession;
});

ipcMain.handle('edit:openSession', async () => {
  const result = await dialog.showOpenDialog(dialogParent(), {
    title: 'Open Viewer project',
    properties: ['openFile'],
    filters: [
      { name: 'InsightAT Viewer project', extensions: ['json'] }
    ]
  });
  if (result.canceled || !result.filePaths.length) return null;
  const filePath = result.filePaths[0];
  editSession = loadSession(filePath);
  sessionPath = filePath;
  if (editSession.images_dir) imagesRoot = editSession.images_dir;
  return { session: editSession, sessionPath };
});

ipcMain.handle('edit:saveSession', async (_event, session) => {
  if (session) editSession = session;
  if (!sessionPath) {
    const result = await dialog.showSaveDialog(dialogParent(), {
      title: 'Save Viewer project',
      defaultPath: 'reconstruction.iat_view.json',
      filters: [{ name: 'InsightAT Viewer project', extensions: ['json'] }]
    });
    if (result.canceled || !result.filePath) return null;
    sessionPath = withProjectExt(result.filePath);
  }
  editSession.sparse_dir = editSession.sparse_dir || currentRoot;
  editSession.images_dir = imagesRoot || editSession.images_dir;
  editSession = saveSession(sessionPath, editSession);
  return { session: editSession, sessionPath };
});

ipcMain.handle('edit:saveSessionAs', async (_event, session) => {
  if (session) editSession = session;
  const result = await dialog.showSaveDialog(dialogParent(), {
    title: 'Save Viewer project as',
    defaultPath: sessionPath || 'reconstruction.iat_view.json',
    filters: [{ name: 'InsightAT Viewer project', extensions: ['json'] }]
  });
  if (result.canceled || !result.filePath) return null;
  sessionPath = withProjectExt(result.filePath);
  editSession.sparse_dir = editSession.sparse_dir || currentRoot;
  editSession.images_dir = imagesRoot || editSession.images_dir;
  editSession = saveSession(sessionPath, editSession);
  return { session: editSession, sessionPath };
});

ipcMain.handle('edit:importGcpCsv', async (_event, session) => {
  if (session) editSession = session;
  const result = await dialog.showOpenDialog(dialogParent(), {
    title: 'Import control points CSV',
    properties: ['openFile'],
    filters: [{ name: 'CSV', extensions: ['csv', 'txt'] }]
  });
  if (result.canceled || !result.filePaths.length) return editSession;
  const imported = parseGcpCsv(fs.readFileSync(result.filePaths[0], 'utf8'));
  for (const gcp of imported) {
    gcp.id = editSession.next_gcp_id++;
    editSession.control_points.push(gcp);
  }
  return editSession;
});

ipcMain.handle('edit:importProjectGcp', async (_event, session) => {
  if (session) editSession = session;
  const result = await dialog.showOpenDialog(dialogParent(), {
    title: 'Import GCP from project.iat',
    properties: ['openFile'],
    filters: [{ name: 'InsightAT project', extensions: ['iat', 'json'] }]
  });
  if (result.canceled || !result.filePaths.length) return editSession;
  const imported = importProjectGcps(result.filePaths[0]);
  for (const gcp of imported) {
    gcp.id = gcp.id || editSession.next_gcp_id++;
    editSession.next_gcp_id = Math.max(editSession.next_gcp_id, Number(gcp.id) + 1);
    editSession.control_points.push(gcp);
  }
  return editSession;
});

ipcMain.handle('edit:runCli', async (event, payload) => {
  const command = payload && payload.command;
  if (!['assist', 'triangulate', 'refine', 'align', 'ba'].includes(command)) {
    return { ok: false, error: `Unknown edit command: ${command}` };
  }
  if (payload.session) editSession = payload.session;
  if (!sessionPath) {
    const tmp = path.join(app.getPath('userData'), 'edit-sessions', 'current.iat_view.json');
    sessionPath = tmp;
  }
  editSession.sparse_dir = editSession.sparse_dir || currentRoot;
  saveSession(sessionPath, editSession);
  const exe = findCliBinary();
  if (!exe) return { ok: false, error: 'isat_edit not found. Set --cli-dir or build CLI tools.' };
  const sparse = editSession.sparse_dir || currentRoot;
  const outSparse = path.join(path.dirname(sessionPath), 'colmap_edit', 'sparse', '0');
  const writeSparse = payload.writeSparse !== false && command !== 'assist' && command !== 'refine';
  const args = [
    command,
    '--sparse', sparse,
    '--session', sessionPath,
    '--out-session', sessionPath
  ];
  if (writeSparse) args.push('--out-sparse', outSparse);
  else args.push('--no-write-sparse');
  if (payload.gcpId != null) args.push('--gcp-id', String(payload.gcpId));
  if (payload.tieId) args.push('--tie-id', String(payload.tieId));
  if (payload.imageId != null) args.push('--image-id', String(payload.imageId));
  if (payload.u != null) args.push('--u', String(payload.u));
  if (payload.v != null) args.push('--v', String(payload.v));
  return await new Promise((resolve) => {
    let stdout = '';
    let stderr = '';
    cliChild = spawn(exe, args, { stdio: ['ignore', 'pipe', 'pipe'] });
    cliChild.stdout.on('data', (chunk) => {
      stdout += chunk.toString();
      const events = parseEvents(chunk.toString());
      for (const ev of events) sendToWindows('edit:cliEvent', ev);
    });
    cliChild.stderr.on('data', (chunk) => {
      stderr += chunk.toString();
    });
    cliChild.on('error', (err) => {
      cliChild = null;
      resolve({ ok: false, error: err.message });
    });
    cliChild.on('close', (code) => {
      cliChild = null;
      const events = parseEvents(stdout);
      const last = [...events].reverse().find((e) => e && e.ok !== undefined && e.type !== 'progress');
      if (code !== 0 || (last && last.ok === false)) {
        resolve({
          ok: false,
          error: (last && last.error) || stderr.trim() || `isat_edit exited ${code}`,
          events
        });
        return;
      }
      try {
        editSession = loadSession(sessionPath);
      } catch (err) {
        resolve({ ok: false, error: err.message, events });
        return;
      }
      resolve({
        ok: true,
        session: editSession,
        sessionPath,
        sparse: writeSparse ? editSession.result_sparse_dir || outSparse : null,
        events
      });
    });
  });
});

ipcMain.handle('gallery:open', async () => {
  createGalleryWindow();
  return true;
});

ipcMain.handle('gallery:close', async () => {
  if (galleryWindow && !galleryWindow.isDestroyed()) galleryWindow.close();
  galleryWindow = null;
  return true;
});

ipcMain.handle('gallery:isOpen', async () => Boolean(galleryWindow && !galleryWindow.isDestroyed()));

ipcMain.handle('gallery:publish', async (_event, payload) => {
  lastGalleryTrack = enrichTrackPayload(payload);
  if (galleryWindow && !galleryWindow.isDestroyed()) {
    galleryWindow.webContents.send('gallery:track', lastGalleryTrack);
  }
  return lastGalleryTrack;
});

ipcMain.handle('gallery:getTrack', async () => lastGalleryTrack);

ipcMain.handle('gcpEditor:open', async () => {
  createGcpEditorWindow();
  return true;
});

ipcMain.handle('gcpEditor:publish', async (_event, payload) => {
  lastGcpEditorState = {
    session: (payload && payload.session) || editSession,
    sessionPath,
    selection: payload && payload.selection ? payload.selection : lastGcpEditorState && lastGcpEditorState.selection,
    cameras: enrichCameras(payload && payload.cameras ? payload.cameras : lastGcpEditorState && lastGcpEditorState.cameras)
  };
  if (payload && payload.session) editSession = payload.session;
  sendToWindows('gcpEditor:state', lastGcpEditorState);
  return lastGcpEditorState;
});

ipcMain.handle('gcpEditor:getState', async () => lastGcpEditorState);

function printViewerHelp() {
  const text = [
    'InsightAT SfM Viewer',
    '',
    'Usage:',
    '  isat_sfm_viewer [--help] [--images DIR] [--project FILE] [--cli-dir DIR] [sparse-or-project]',
    '',
    'Open a COLMAP sparse reconstruction for human viewing and measurement.',
    'sparse-dir should contain cameras/images/points3D as .bin or .txt.',
    '',
    'This window is for people. Agents should query reconstruction results with',
    'isat inspect-result --work DIR, inspect a Viewer project with',
    'isat inspect-edit --project FILE, and submit observations with',
    'isat_edit observe --image-id ID --u U --v V. Do not open the Viewer for Agent work.',
    ''
  ].join('\n');
  process.stdout.write(text);
}

app.whenReady().then(() => {
  if (process.argv.includes('--help') || process.argv.includes('-h')) {
    printViewerHelp();
    app.exit(0);
    return;
  }
  Menu.setApplicationMenu(null);
  launchOptions = parseLaunchArgs();
  if (launchOptions.images) imagesRoot = launchOptions.images;
  if (launchOptions.session && fs.existsSync(launchOptions.session)) {
    try {
      editSession = loadSession(launchOptions.session);
      sessionPath = launchOptions.session;
      if (editSession.images_dir) imagesRoot = editSession.images_dir;
      initialPath = launchOptions.session;
    } catch (_) {
      initialPath = launchOptions.sparse;
    }
  } else {
    initialPath = launchOptions.sparse;
  }
  createWindow();
});

app.on('before-quit', () => {
  if (modelWorker) modelWorker.terminate();
  if (cliChild) cliChild.kill();
});

app.on('window-all-closed', () => {
  if (process.platform !== 'darwin') app.quit();
});

app.on('activate', () => {
  if (BrowserWindow.getAllWindows().length === 0) createWindow();
});
