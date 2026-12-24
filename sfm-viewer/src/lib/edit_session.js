'use strict';

const fs = require('fs');
const path = require('path');

const FORMAT = 'isat_edit_session_v1';

function emptySession(sparseDir, imagesDir) {
  return {
    format: FORMAT,
    sparse_dir: sparseDir || '',
    images_dir: imagesDir || '',
    aligned: false,
    next_tie_id: 1,
    next_gcp_id: 1,
    tie_edits: { deleted: [], modified: [], added: [] },
    control_points: []
  };
}

function isSessionPath(filePath) {
  return Boolean(filePath) && String(filePath).endsWith('.isat_edit.json');
}

function normalizeSession(raw, sparseDir, imagesDir) {
  const session = emptySession(sparseDir, imagesDir);
  if (!raw || typeof raw !== 'object') return session;
  session.sparse_dir = raw.sparse_dir || sparseDir || '';
  session.images_dir = raw.images_dir || imagesDir || '';
  session.aligned = Boolean(raw.aligned);
  session.next_tie_id = Number(raw.next_tie_id) || 1;
  session.next_gcp_id = Number(raw.next_gcp_id) || 1;
  session.result_sparse_dir = raw.result_sparse_dir || '';
  session.sim3 = raw.sim3 || null;
  session.ba_rmse_px = raw.ba_rmse_px;
  if (raw.assist) session.assist = raw.assist;
  const edits = raw.tie_edits || {};
  session.tie_edits = {
    deleted: Array.isArray(edits.deleted) ? edits.deleted.map(Number) : [],
    modified: Array.isArray(edits.modified) ? edits.modified : [],
    added: Array.isArray(edits.added) ? edits.added : []
  };
  session.control_points = Array.isArray(raw.control_points) ? raw.control_points : [];
  for (const gcp of session.control_points) {
    session.next_gcp_id = Math.max(session.next_gcp_id, Number(gcp.id || 0) + 1);
  }
  for (const tie of session.tie_edits.added) {
    const n = Number(String(tie.id || '').replace(/\D/g, '')) || 0;
    session.next_tie_id = Math.max(session.next_tie_id, n + 1);
  }
  return session;
}

function loadSession(filePath) {
  const raw = JSON.parse(fs.readFileSync(filePath, 'utf8'));
  if (raw.format && raw.format !== FORMAT) {
    throw new Error(`Unsupported session format: ${raw.format}`);
  }
  return normalizeSession(raw, raw.sparse_dir, raw.images_dir);
}

function saveSession(filePath, session) {
  const dir = path.dirname(filePath);
  fs.mkdirSync(dir, { recursive: true });
  const out = normalizeSession(session, session.sparse_dir, session.images_dir);
  fs.writeFileSync(filePath, JSON.stringify(out, null, 2));
  return out;
}

function parseGcpCsv(text) {
  const lines = String(text).split(/\r?\n/).map((l) => l.trim()).filter(Boolean);
  if (!lines.length) return [];
  const split = (line) => line.split(/[,;\s]+/).filter((x) => x.length);
  let start = 0;
  const header = split(lines[0]).map((h) => h.toLowerCase());
  const hasHeader = header.includes('x') && header.includes('y') && header.includes('z');
  if (hasHeader) start = 1;
  const idx = (name, fallback) => {
    const i = header.indexOf(name);
    return i >= 0 ? i : fallback;
  };
  const out = [];
  for (let i = start; i < lines.length; i++) {
    if (lines[i][0] === '#') continue;
    const cols = split(lines[i]);
    if (cols.length < 3) continue;
    const name = hasHeader ? cols[idx('name', 0)] : cols[0];
    const x = Number(hasHeader ? cols[idx('x', 1)] : cols[cols.length >= 4 ? 1 : 0]);
    const y = Number(hasHeader ? cols[idx('y', 2)] : cols[cols.length >= 4 ? 2 : 1]);
    const z = Number(hasHeader ? cols[idx('z', 3)] : cols[cols.length >= 4 ? 3 : 2]);
    if (![x, y, z].every(Number.isFinite)) continue;
    const sx = hasHeader && header.includes('sx') ? Number(cols[idx('sx', -1)]) : 0;
    const sy = hasHeader && header.includes('sy') ? Number(cols[idx('sy', -1)]) : 0;
    const sz = hasHeader && header.includes('sz') ? Number(cols[idx('sz', -1)]) : 0;
    let type = 'full';
    if (hasHeader && header.includes('type')) type = String(cols[idx('type', -1)] || 'full').toLowerCase();
    if (!['full', 'horizontal', 'vertical', 'check'].includes(type)) type = 'full';
    out.push({
      name: name || `GCP_${out.length + 1}`,
      xyz: [x, y, z],
      sigma: [sx || 0, sy || 0, sz || 0],
      cov: [(sx || 0) ** 2, (sy || 0) ** 2, (sz || 0) ** 2, 0, 0, 0],
      type,
      observations: []
    });
  }
  return out;
}

function importProjectGcps(projectPath) {
  const raw = JSON.parse(fs.readFileSync(projectPath, 'utf8'));
  const project = raw.project || raw;
  const db = project.gcp_database;
  const items = [];
  const pushGcp = (g) => {
    if (!g) return;
    items.push({
      id: g.gcp_id,
      name: g.gcp_name || `GCP_${g.gcp_id}`,
      xyz: [Number(g.x) || 0, Number(g.y) || 0, Number(g.z) || 0],
      cov: [
        Number(g.cov_xx) || 0,
        Number(g.cov_yy) || 0,
        Number(g.cov_zz) || 0,
        Number(g.cov_xy) || 0,
        Number(g.cov_xz) || 0,
        Number(g.cov_yz) || 0
      ],
      type: 'full',
      observations: Array.isArray(g.observations)
        ? g.observations.map((o) => ({
            image_id: o.image_id,
            u: o.pixel_x,
            v: o.pixel_y
          }))
        : []
    });
  };
  if (Array.isArray(db)) {
    for (const entry of db) pushGcp(entry.value || entry);
  } else if (db && typeof db === 'object') {
    for (const value of Object.values(db)) pushGcp(value);
  }
  return items;
}

function normalizeObservation(obs) {
  if (!obs || typeof obs !== 'object') return obs;
  const imageId = Number(obs.imageId != null ? obs.imageId : obs.image_id);
  return {
    ...obs,
    imageId,
    image_id: imageId,
    u: Number(obs.u),
    v: Number(obs.v)
  };
}

function applyTrackOverlay(session, sourceIndex, pointId, track) {
  if (!session) return (track || []).map(normalizeObservation);
  const deleted = session.tie_edits.deleted.map(Number);
  if (deleted.includes(Number(sourceIndex))) return [];
  const modified = session.tie_edits.modified.find(
    (m) => Number(m.source_index) === Number(sourceIndex) ||
      (m.source_index == null && Number(m.point_id) === Number(pointId))
  );
  if (modified && Array.isArray(modified.observations)) {
    return modified.observations.map(normalizeObservation);
  }
  return (track || []).map(normalizeObservation);
}

module.exports = {
  FORMAT,
  emptySession,
  isSessionPath,
  normalizeSession,
  loadSession,
  saveSession,
  parseGcpCsv,
  importProjectGcps,
  normalizeObservation,
  applyTrackOverlay
};
