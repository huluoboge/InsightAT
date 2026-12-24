import { residual } from './lib/camera_project.js';

const metaEl = document.getElementById('meta');
const galleryMeta = document.getElementById('galleryMeta');
const gcpList = document.getElementById('gcpList');
const gridEl = document.getElementById('grid');
const viewModeEl = document.getElementById('viewMode');
const pageSizeEl = document.getElementById('pageSize');
const patchRadiusEl = document.getElementById('patchRadius');
const patchRadiusVal = document.getElementById('patchRadiusVal');
const imageFilterEl = document.getElementById('imageFilter');
const pageLabel = document.getElementById('pageLabel');
const cliStatus = document.getElementById('cliStatus');
const errorEl = document.getElementById('error');
const xyzReconEl = document.getElementById('xyzRecon');

const imageCache = new Map();
let state = { session: null, cameras: [], selection: null };
let page = 0;
let tiles = [];
let busy = false;
let pendingAuto = false;
let pendingAssist = false;
let renderToken = 0;
let userPickedView = false;

function pageSize() {
  return Number(pageSizeEl.value) || 9;
}

function patchRadius() {
  return Number(patchRadiusEl.value) || 96;
}

function imageFilter() {
  return String(imageFilterEl.value || '')
    .trim()
    .toLowerCase();
}

function showError(message) {
  if (!message) {
    errorEl.hidden = true;
    errorEl.textContent = '';
    return;
  }
  errorEl.hidden = false;
  errorEl.textContent = message;
}

function selectedGcp() {
  if (!state.session || !state.selection || state.selection.kind !== 'gcp') return null;
  return (state.session.control_points || []).find((g) => Number(g.id) === Number(state.selection.id)) || null;
}

function cameraById(id) {
  return (state.cameras || []).find((c) => Number(c.id) === Number(id)) || null;
}

function observationImageId(obs) {
  return Number(obs.imageId != null ? obs.imageId : obs.image_id);
}

function loadImage(url) {
  if (!url) return Promise.reject(new Error('no url'));
  if (imageCache.has(url)) return imageCache.get(url);
  const p = new Promise((resolve, reject) => {
    const img = new Image();
    img.onload = () => resolve(img);
    img.onerror = () => reject(new Error('load failed'));
    img.src = url;
  });
  imageCache.set(url, p);
  return p;
}

function fillFields(gcp) {
  if (!gcp) return;
  document.getElementById('gcpName').value = gcp.name || '';
  document.getElementById('gcpType').value = gcp.type || 'full';
  document.getElementById('gcpX').value = gcp.xyz ? gcp.xyz[0] : '';
  document.getElementById('gcpY').value = gcp.xyz ? gcp.xyz[1] : '';
  document.getElementById('gcpZ').value = gcp.xyz ? gcp.xyz[2] : '';
  const sigma = gcp.sigma || [0, 0, 0];
  document.getElementById('gcpSx').value = sigma[0] || 0;
  document.getElementById('gcpSy').value = sigma[1] || 0;
  document.getElementById('gcpSz').value = sigma[2] || 0;
  xyzReconEl.textContent = gcp.xyz_recon
    ? `Recon XYZ (${gcp.xyz_recon.map((v) => Number(v).toFixed(3)).join(', ')})`
    : 'No reconstruction XYZ yet';
}

function renderList() {
  gcpList.innerHTML = '';
  const gcps = (state.session && state.session.control_points) || [];
  for (const gcp of gcps) {
    const li = document.createElement('li');
    const mark = gcp.type === 'check' ? '▽' : '△';
    li.textContent = `${mark} ${gcp.name || gcp.id} · ${gcp.type || 'full'} · ${(gcp.observations || []).length} obs`;
    if (state.selection && Number(state.selection.id) === Number(gcp.id)) li.classList.add('active');
    li.addEventListener('click', () => selectGcp(gcp.id));
    gcpList.appendChild(li);
  }
}

function drawSymbol(ctx, x, y, kind) {
  ctx.save();
  ctx.lineWidth = 1.8;
  if (kind === 'pred') {
    ctx.strokeStyle = '#7dcea0';
    ctx.beginPath();
    ctx.moveTo(x - 12, y);
    ctx.lineTo(x + 12, y);
    ctx.moveTo(x, y - 12);
    ctx.lineTo(x, y + 12);
    ctx.stroke();
  } else if (kind === 'check' || kind === 'gcp') {
    ctx.strokeStyle = kind === 'check' ? '#f5b041' : '#5dade2';
    ctx.beginPath();
    if (kind === 'check') {
      ctx.moveTo(x, y + 8);
      ctx.lineTo(x - 8, y - 6);
      ctx.lineTo(x + 8, y - 6);
    } else {
      ctx.moveTo(x, y - 8);
      ctx.lineTo(x - 8, y + 6);
      ctx.lineTo(x + 8, y + 6);
    }
    ctx.closePath();
    ctx.stroke();
    ctx.fillStyle = ctx.strokeStyle;
    ctx.beginPath();
    ctx.arc(x, y, 2.2, 0, Math.PI * 2);
    ctx.fill();
  } else if (kind === 'browse') {
    ctx.restore();
    return;
  }
  ctx.restore();
}

function currentViewMode(gcp) {
  if (!userPickedView && gcp && !(gcp.observations || []).length) return 'full';
  return viewModeEl.value;
}

function drawPatch(canvas, img, tile, mode) {
  const ctx = canvas.getContext('2d');
  const css = canvas.clientWidth || 240;
  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  canvas.width = Math.floor(css * dpr);
  canvas.height = Math.floor(css * dpr);
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.fillStyle = '#0d0f13';
  ctx.fillRect(0, 0, css, css);

  const u = tile.u;
  const v = tile.v;
  const iw = img.naturalWidth || tile.width || 1;
  const ih = img.naturalHeight || tile.height || 1;
  let mapPoint = (pu, pv) => [pu, pv];
  let unmapPoint = (x, y) => [x, y];
  if (mode === 'full') {
    const scale = Math.min(css / iw, css / ih);
    const dw = iw * scale;
    const dh = ih * scale;
    const ox = (css - dw) / 2;
    const oy = (css - dh) / 2;
    ctx.drawImage(img, 0, 0, iw, ih, ox, oy, dw, dh);
    mapPoint = (pu, pv) => [ox + (pu / iw) * dw, oy + (pv / ih) * dh];
    unmapPoint = (x, y) => [((x - ox) / dw) * iw, ((y - oy) / dh) * ih];
  } else {
    const r = patchRadius();
    const x0 = Math.max(0, Math.min(iw - 1, u - r));
    const y0 = Math.max(0, Math.min(ih - 1, v - r));
    const x1 = Math.max(x0 + 1, Math.min(iw, u + r));
    const y1 = Math.max(y0 + 1, Math.min(ih, v + r));
    const sw = x1 - x0;
    const sh = y1 - y0;
    ctx.imageSmoothingEnabled = false;
    ctx.drawImage(img, x0, y0, sw, sh, 0, 0, css, css);
    mapPoint = (pu, pv) => [((pu - x0) / sw) * css, ((pv - y0) / sh) * css];
    unmapPoint = (x, y) => [x0 + (x / css) * sw, y0 + (y / css) * sh];
  }
  const [sx, sy] = mapPoint(u, v);
  const gcp = selectedGcp();
  const symbol = tile.kind === 'pred' ? 'pred' : tile.kind === 'browse' ? 'browse' : gcp && gcp.type === 'check' ? 'check' : 'gcp';
  drawSymbol(ctx, sx, sy, symbol);
  if (tile.predU != null && tile.predV != null && tile.kind !== 'pred') {
    const [px, py] = mapPoint(tile.predU, tile.predV);
    drawSymbol(ctx, px, py, 'pred');
    ctx.strokeStyle = '#ff8a80';
    ctx.beginPath();
    ctx.moveTo(sx, sy);
    ctx.lineTo(px, py);
    ctx.stroke();
  }
  const err = tile.err != null ? `  ${Number(tile.err).toFixed(2)} px` : '';
  const mark = tile.kind === 'pred' ? '+' : tile.kind === 'browse' ? '·' : '△';
  const label = `${mark} (${u.toFixed(1)}, ${v.toFixed(1)})${err}`;
  ctx.font = '11px sans-serif';
  const tw = ctx.measureText(label).width + 8;
  ctx.fillStyle = 'rgba(0,0,0,0.65)';
  ctx.fillRect(6, css - 22, tw, 16);
  ctx.fillStyle = tile.kind === 'pred' ? '#7dcea0' : '#5dade2';
  ctx.fillText(label, 10, css - 10);
  canvas._unmap = unmapPoint;
}

function matchesFilter(tile) {
  const q = imageFilter();
  if (!q) return true;
  return String(tile.name || '')
    .toLowerCase()
    .includes(q) || String(tile.imageId).includes(q);
}

function buildTiles() {
  const gcp = selectedGcp();
  tiles = [];
  if (!gcp) return;
  const measured = new Set();
  for (const o of gcp.observations || []) {
    const imageId = observationImageId(o);
    measured.add(imageId);
    const cam = cameraById(imageId);
    const item = {
      kind: 'measured',
      imageId,
      name: cam ? cam.name : `image ${imageId}`,
      width: cam ? cam.width : 0,
      height: cam ? cam.height : 0,
      u: Number(o.u),
      v: Number(o.v),
      url: cam && cam.url ? cam.url : null
    };
    if (cam && gcp.xyz_recon) {
      const r = residual(cam, gcp.xyz_recon, item.u, item.v);
      if (r) {
        item.predU = r.predU;
        item.predV = r.predV;
        item.err = r.err;
      }
    }
    tiles.push(item);
  }
  const assist = state.session && state.session.assist;
  let candidateCount = 0;
  if (assist && Number(assist.gcp_id) === Number(gcp.id)) {
    for (const c of assist.candidates || []) {
      const imageId = Number(c.imageId != null ? c.imageId : c.image_id);
      if (measured.has(imageId)) continue;
      const cam = cameraById(imageId);
      const u = Number(c.u);
      const v = Number(c.v);
      if (cam && (u < 0 || v < 0 || u > cam.width || v > cam.height)) continue;
      candidateCount += 1;
      tiles.push({
        kind: 'pred',
        imageId,
        name: c.name || (cam ? cam.name : `image ${imageId}`),
        width: cam ? cam.width : 0,
        height: cam ? cam.height : 0,
        u,
        v,
        angle: c.angle,
        url: cam && cam.url ? cam.url : null
      });
    }
  }
  if (!(gcp.observations || []).length && candidateCount === 0) {
    const cameras = [...(state.cameras || [])].sort((a, b) => String(a.name || '').localeCompare(String(b.name || '')));
    for (const cam of cameras) {
      tiles.push({
        kind: 'browse',
        imageId: Number(cam.id),
        name: cam.name || `image ${cam.id}`,
        width: cam.width || 0,
        height: cam.height || 0,
        u: (cam.width || 1) * 0.5,
        v: (cam.height || 1) * 0.5,
        url: cam.url || null
      });
    }
  }
  tiles = tiles.filter(matchesFilter);
}

async function renderPage() {
  const token = ++renderToken;
  const gcp = selectedGcp();
  buildTiles();
  const size = pageSize();
  gridEl.className = `grid cols-${size === 12 ? 4 : 3}`;
  gridEl.innerHTML = '';
  if (!gcp) {
    pageLabel.textContent = '0 / 0';
    galleryMeta.textContent = 'Select a control point to edit observations';
    return;
  }
  const browseOnly = tiles.length > 0 && tiles.every((t) => t.kind === 'browse');
  if (!userPickedView) viewModeEl.value = browseOnly ? 'full' : 'patch';
  const measuredCount = (gcp.observations || []).length;
  const assist = state.session && state.session.assist;
  const candidateCount =
    assist && Number(assist.gcp_id) === Number(gcp.id)
      ? (assist.candidates || []).filter((c) => {
          const imageId = Number(c.imageId != null ? c.imageId : c.image_id);
          if ((gcp.observations || []).some((o) => observationImageId(o) === imageId)) return false;
          const cam = cameraById(imageId);
          const u = Number(c.u);
          const v = Number(c.v);
          return !(cam && (u < 0 || v < 0 || u > cam.width || v > cam.height));
        }).length
      : 0;
  const totalPages = Math.max(1, Math.ceil(tiles.length / size) || 1);
  page = Math.min(page, totalPages - 1);
  pageLabel.textContent = tiles.length ? `${page + 1} / ${totalPages}` : '0 / 0';
  galleryMeta.textContent = browseOnly
    ? `${gcp.name || gcp.id} · click a full image to place the first measurement`
    : `${gcp.name || gcp.id} · ${measuredCount} measured · ${candidateCount} candidates`;
  const start = page * size;
  const slice = tiles.slice(start, start + size);
  const mode = currentViewMode(gcp);
  for (let i = 0; i < slice.length; i++) {
    if (token !== renderToken) return;
    const tile = slice[i];
    const el = document.createElement('div');
    el.className = `tile ${tile.kind === 'pred' ? 'candidate' : tile.kind === 'browse' ? 'browse' : 'measured'}`;
    const head = document.createElement('div');
    head.className = 'tile-head';
    const angle = tile.angle != null ? ` · ∠${Number(tile.angle).toFixed(1)}°` : '';
    const mark = tile.kind === 'pred' ? '+' : tile.kind === 'browse' ? '·' : '△';
    const title = document.createElement('span');
    title.textContent = `${start + i + 1}. ${tile.name} · ${mark}${angle}`;
    head.appendChild(title);
    if (tile.kind === 'measured') {
      const del = document.createElement('button');
      del.type = 'button';
      del.textContent = '×';
      del.title = 'Delete observation';
      del.addEventListener('click', (ev) => {
        ev.stopPropagation();
        deleteObservation(tile.imageId);
      });
      head.appendChild(del);
    }
    const body = document.createElement('div');
    body.className = 'tile-body';
    const canvas = document.createElement('canvas');
    body.appendChild(canvas);
    el.appendChild(head);
    el.appendChild(body);
    gridEl.appendChild(el);
    if (!tile.url) {
      el.classList.add('empty');
      body.textContent = 'Image not found';
      continue;
    }
    try {
      const img = await loadImage(tile.url);
      if (token !== renderToken) return;
      drawPatch(canvas, img, tile, mode);
      canvas.addEventListener('click', (ev) => onTileClick(canvas, tile, ev));
    } catch (_) {
      el.classList.add('empty');
      body.textContent = 'Load failed';
    }
  }
}

async function persist() {
  if (state.session) await window.sfmViewer.setSession(state.session);
}

async function publish() {
  await window.sfmViewer.publishGcpEditor({ selection: state.selection, session: state.session });
}

async function selectGcp(id) {
  state.selection = { kind: 'gcp', id: Number(id) };
  page = 0;
  userPickedView = false;
  fillFields(selectedGcp());
  renderList();
  await renderPage();
  await publish();
  await ensureAssist();
}

async function runCli(command, extra) {
  cliStatus.textContent = `Running ${command}…`;
  await persist();
  const result = await window.sfmViewer.runEditCli({
    command,
    session: state.session,
    gcpId: extra && extra.gcpId,
    imageId: extra && extra.imageId,
    u: extra && extra.u,
    v: extra && extra.v,
    writeSparse: false
  });
  if (!result.ok) {
    cliStatus.textContent = result.error || `${command} failed`;
    showError(result.error);
    return result;
  }
  showError(null);
  state.session = result.session;
  cliStatus.textContent = `${command} done`;
  return result;
}

function lastObservation(gcp) {
  const obs = (gcp && gcp.observations) || [];
  return obs.length ? obs[obs.length - 1] : null;
}

async function runAuto() {
  const gcp = selectedGcp();
  if (!gcp) return;
  const obs = gcp.observations || [];
  if (!obs.length) {
    await renderPage();
    return;
  }
  const last = lastObservation(gcp);
  const imageId = observationImageId(last);
  if (obs.length < 2) {
    await runCli('assist', { gcpId: gcp.id, imageId, u: last.u, v: last.v });
  } else {
    await runCli('triangulate', { gcpId: gcp.id });
    await runCli('refine', { gcpId: gcp.id });
    const latest = selectedGcp();
    const last2 = lastObservation(latest) || last;
    await runCli('assist', {
      gcpId: gcp.id,
      imageId: observationImageId(last2),
      u: last2.u,
      v: last2.v
    });
  }
  fillFields(selectedGcp());
  renderList();
  await renderPage();
  await publish();
}

async function scheduleAuto() {
  if (busy) {
    pendingAuto = true;
    return;
  }
  busy = true;
  try {
    await runAuto();
  } finally {
    busy = false;
    if (pendingAuto) {
      pendingAuto = false;
      scheduleAuto();
    } else if (pendingAssist) {
      pendingAssist = false;
      ensureAssist();
    }
  }
}

function assistReady(gcp) {
  const assist = state.session && state.session.assist;
  return Boolean(
    gcp &&
      assist &&
      Number(assist.gcp_id) === Number(gcp.id) &&
      Array.isArray(assist.candidates) &&
      assist.candidates.length
  );
}

async function ensureAssist() {
  const gcp = selectedGcp();
  if (!gcp || !(gcp.observations || []).length || assistReady(gcp)) return;
  if (busy) {
    pendingAssist = true;
    return;
  }
  busy = true;
  try {
    const last = lastObservation(gcp);
    await runCli('assist', {
      gcpId: gcp.id,
      imageId: observationImageId(last),
      u: last.u,
      v: last.v
    });
    fillFields(selectedGcp());
    renderList();
    await renderPage();
    await publish();
  } finally {
    busy = false;
    if (pendingAuto) {
      pendingAuto = false;
      scheduleAuto();
    } else if (pendingAssist) {
      pendingAssist = false;
      ensureAssist();
    }
  }
}

async function onTileClick(canvas, tile, ev) {
  const gcp = selectedGcp();
  if (!gcp || !canvas._unmap || busy) return;
  const rect = canvas.getBoundingClientRect();
  const [u, v] = canvas._unmap(ev.clientX - rect.left, ev.clientY - rect.top);
  gcp.observations = (gcp.observations || []).filter((o) => observationImageId(o) !== Number(tile.imageId));
  gcp.observations.push({
    image_id: tile.imageId,
    imageId: tile.imageId,
    image: tile.name,
    u,
    v
  });
  gcp.dirty = true;
  if (imageFilterEl.value) {
    imageFilterEl.value = '';
    page = 0;
  }
  await persist();
  await publish();
  await scheduleAuto();
}

async function deleteObservation(imageId) {
  const gcp = selectedGcp();
  if (!gcp || busy) return;
  gcp.observations = (gcp.observations || []).filter((o) => observationImageId(o) !== Number(imageId));
  gcp.dirty = true;
  if (!gcp.observations.length) {
    delete gcp.xyz_recon;
    if (state.session && state.session.assist && Number(state.session.assist.gcp_id) === Number(gcp.id)) {
      delete state.session.assist;
    }
  }
  await persist();
  fillFields(gcp);
  renderList();
  await renderPage();
  await publish();
  if ((gcp.observations || []).length) await scheduleAuto();
}

function ensureSelection() {
  if (state.selection && selectedGcp()) return;
  const first = state.session && state.session.control_points && state.session.control_points[0];
  state.selection = first ? { kind: 'gcp', id: Number(first.id) } : null;
}

function applyState(next) {
  if (!next) return;
  if (busy) {
    if (next.cameras) state.cameras = next.cameras;
    return;
  }
  state = {
    session: next.session || state.session,
    cameras: next.cameras || state.cameras,
    selection: next.selection || state.selection
  };
  ensureSelection();
  const gcp = selectedGcp();
  metaEl.textContent = gcp
    ? `${gcp.name || gcp.id} · ${(gcp.observations || []).length} observations`
    : 'Select a control point in the 3D view';
  fillFields(gcp);
  renderList();
  renderPage().then(() => ensureAssist());
}

async function importGcps(kind) {
  if (!state.session) return;
  const before = new Set((state.session.control_points || []).map((g) => Number(g.id)));
  const next =
    kind === 'csv'
      ? await window.sfmViewer.importGcpCsv(state.session)
      : await window.sfmViewer.importProjectGcp(state.session);
  if (!next) return;
  state.session = next;
  const added = (state.session.control_points || []).find((g) => !before.has(Number(g.id)));
  await persist();
  if (added) await selectGcp(added.id);
  else {
    renderList();
    await publish();
  }
}

document.getElementById('importCsvBtn').addEventListener('click', () => importGcps('csv'));
document.getElementById('importProjectBtn').addEventListener('click', () => importGcps('project'));

document.getElementById('newGcpBtn').addEventListener('click', async () => {
  if (!state.session) return;
  const gcp = {
    id: state.session.next_gcp_id++,
    name: `GCP_${state.session.next_gcp_id - 1}`,
    type: document.getElementById('gcpType').value || 'full',
    xyz: [0, 0, 0],
    sigma: [0, 0, 0],
    observations: [],
    dirty: true
  };
  gcp.cov = [gcp.sigma[0] ** 2, gcp.sigma[1] ** 2, gcp.sigma[2] ** 2, 0, 0, 0];
  state.session.control_points.push(gcp);
  await persist();
  await selectGcp(gcp.id);
});

document.getElementById('deleteBtn').addEventListener('click', async () => {
  const gcp = selectedGcp();
  if (!gcp) return;
  state.session.control_points = state.session.control_points.filter((g) => Number(g.id) !== Number(gcp.id));
  state.selection = state.session.control_points[0]
    ? { kind: 'gcp', id: state.session.control_points[0].id }
    : null;
  await persist();
  applyState(state);
  await publish();
});

document.getElementById('applyBtn').addEventListener('click', async () => {
  const gcp = selectedGcp();
  if (!gcp) return;
  gcp.name = document.getElementById('gcpName').value || gcp.name;
  gcp.type = document.getElementById('gcpType').value;
  gcp.xyz = [
    Number(document.getElementById('gcpX').value) || 0,
    Number(document.getElementById('gcpY').value) || 0,
    Number(document.getElementById('gcpZ').value) || 0
  ];
  gcp.sigma = [
    Number(document.getElementById('gcpSx').value) || 0,
    Number(document.getElementById('gcpSy').value) || 0,
    Number(document.getElementById('gcpSz').value) || 0
  ];
  gcp.cov = [gcp.sigma[0] ** 2, gcp.sigma[1] ** 2, gcp.sigma[2] ** 2, 0, 0, 0];
  await persist();
  renderList();
  await publish();
});

viewModeEl.addEventListener('change', () => {
  userPickedView = true;
  renderPage();
});
pageSizeEl.addEventListener('change', () => {
  page = 0;
  renderPage();
});
patchRadiusEl.addEventListener('input', () => {
  patchRadiusVal.textContent = patchRadiusEl.value;
  if (viewModeEl.value === 'patch') renderPage();
});
imageFilterEl.addEventListener('input', () => {
  page = 0;
  renderPage();
});
document.getElementById('prevBtn').addEventListener('click', () => {
  if (page > 0) {
    page -= 1;
    renderPage();
  }
});
document.getElementById('nextBtn').addEventListener('click', () => {
  const totalPages = Math.max(1, Math.ceil(tiles.length / pageSize()));
  if (page < totalPages - 1) {
    page += 1;
    renderPage();
  }
});
window.addEventListener('resize', () => renderPage());

const helpBtn = document.getElementById('helpBtn');
if (helpBtn) helpBtn.addEventListener('click', () => window.sfmViewer.openHelp());
window.addEventListener('keydown', (ev) => {
  if (ev.key === 'F1') {
    ev.preventDefault();
    window.sfmViewer.openHelp();
  }
});
window.sfmViewer.onGcpEditorState(applyState);
window.sfmViewer.onEditCliEvent((ev) => {
  if (ev && ev.type === 'progress' && ev.data) {
    cliStatus.textContent = `${ev.data.step || 'cli'} · ${ev.data.message || ''}`;
  }
});
window.sfmViewer.getGcpEditorState().then(applyState);
