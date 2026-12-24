import * as THREE from './vendor/three.module.js';
import { MeshLabTrackballControls } from './vendor/meshlab_trackball.js';
import { createEditor } from './editor.js';
import { residual } from './lib/camera_project.js';

const canvas = document.getElementById('c');
const pathLabel = document.getElementById('pathLabel');
const statPoints = document.getElementById('statPoints');
const statCameras = document.getElementById('statCameras');
const statFormat = document.getElementById('statFormat');
const statFiltered = document.getElementById('statFiltered');
const errorEl = document.getElementById('error');
const minObsInput = document.getElementById('minObs');
const minObsVal = document.getElementById('minObsVal');
const pointSizeInput = document.getElementById('pointSize');
const frustumScaleInput = document.getElementById('frustumScale');
const showPointsInput = document.getElementById('showPoints');
const showGcpsInput = document.getElementById('showGcps');
const showCamerasInput = document.getElementById('showCameras');
const showAxesInput = document.getElementById('showAxes');
const showTrackballInput = document.getElementById('showTrackball');
const trackGalleryBtn = document.getElementById('trackGalleryBtn');
const imagesLabel = document.getElementById('imagesLabel');
const pickPanel = document.getElementById('pickPanel');
const pickTitle = document.getElementById('pickTitle');
const pickInfo = document.getElementById('pickInfo');
const obsList = document.getElementById('obsList');
const imagePanel = document.getElementById('imagePanel');
const obsImage = document.getElementById('obsImage');
const crosshair = document.getElementById('crosshair');
const hintEl = document.getElementById('hint');
const gcpLabelsEl = document.getElementById('gcpLabels');
const loadingEl = document.getElementById('loading');
const loadingText = document.getElementById('loadingText');
const loadingProgress = document.getElementById('loadingProgress');
const openBtn = document.getElementById('openBtn');

/** @type {'none'|'point'|'camera'} */
let pickMode = 'none';
let sceneData = null;
let cameraById = new Map();
let pointsMesh = null;
let frustumBody = null;
let frustumAxes = null;
let trackballGizmo = null;
let highlightGroup = null;
let gcpGroup = null;
const gcpSpriteCache = new Map();
let hoverGcpId = null;
const GCP_MARK_PX = 18;
let visibleIndices = [];
let pickIndex = -1;
let sceneRadius = 1;
let filteredOutCount = 0;
let selectedTrackObservations = [];
let editor = null;

const renderer = new THREE.WebGLRenderer({ canvas, antialias: true, alpha: true });
renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));

const scene = new THREE.Scene();
const camera = new THREE.PerspectiveCamera(55, 1, 0.01, 1e6);
camera.position.set(0, 0, 5);
camera.up.set(0, 1, 0);

// MeshLab-style virtual-sphere trackball (same math as RenderRotationTool).
const controls = new MeshLabTrackballControls(camera, canvas);
controls.rotateSpeed = 1.0;
controls.panSpeed = 1.0;

scene.add(new THREE.AmbientLight(0xffffff, 0.9));

function shortPath(value) {
  if (!value) return '(auto)';
  if (value.length <= 42) return value;
  return `...${value.slice(-39)}`;
}

function setImagesLabel(root) {
  imagesLabel.textContent = `Images: ${shortPath(root)}`;
  imagesLabel.title = root || '';
}

/** Pivot gizmo: wire sphere + RGB world axes (MeshLab-style trackball cue). */
function ensureTrackballGizmo() {
  if (trackballGizmo) return;
  trackballGizmo = new THREE.Group();
  trackballGizmo.name = 'trackballGizmo';

  const sphere = new THREE.Mesh(
    new THREE.SphereGeometry(1, 32, 24),
    new THREE.MeshBasicMaterial({
      color: 0x88aacc,
      transparent: true,
      opacity: 0.12,
      depthWrite: false
    })
  );
  trackballGizmo.add(sphere);

  const wire = new THREE.LineSegments(
    new THREE.WireframeGeometry(new THREE.SphereGeometry(1, 16, 12)),
    new THREE.LineBasicMaterial({
      color: 0xa8c4e0,
      transparent: true,
      opacity: 0.45
    })
  );
  trackballGizmo.add(wire);

  // Meridian rings for rolling-ball feel
  const ringMat = new THREE.LineBasicMaterial({ color: 0x6a8aaa, transparent: true, opacity: 0.55 });
  const ringGeo = new THREE.BufferGeometry().setFromPoints(
    Array.from({ length: 65 }, (_, i) => {
      const t = (i / 64) * Math.PI * 2;
      return new THREE.Vector3(Math.cos(t), Math.sin(t), 0);
    })
  );
  const ringXY = new THREE.LineLoop(ringGeo, ringMat);
  const ringXZ = new THREE.LineLoop(ringGeo.clone(), ringMat.clone());
  ringXZ.rotation.x = Math.PI / 2;
  const ringYZ = new THREE.LineLoop(ringGeo.clone(), ringMat.clone());
  ringYZ.rotation.y = Math.PI / 2;
  trackballGizmo.add(ringXY);
  trackballGizmo.add(ringXZ);
  trackballGizmo.add(ringYZ);

  // World RGB axes
  const axisLen = 1.25;
  const mkAxis = (to, color) => {
    const g = new THREE.BufferGeometry().setAttribute(
      'position',
      new THREE.Float32BufferAttribute([0, 0, 0, to[0], to[1], to[2]], 3)
    );
    return new THREE.Line(g, new THREE.LineBasicMaterial({ color, linewidth: 2 }));
  };
  trackballGizmo.add(mkAxis([axisLen, 0, 0], 0xff4444));
  trackballGizmo.add(mkAxis([0, axisLen, 0], 0x44dd66));
  trackballGizmo.add(mkAxis([0, 0, axisLen], 0x4488ff));

  trackballGizmo.visible = showTrackballInput.checked;
  scene.add(trackballGizmo);
}

function syncTrackballGizmo() {
  if (!trackballGizmo) return;
  trackballGizmo.position.copy(controls.target);
  const dist = camera.position.distanceTo(controls.target);
  const s = Math.max(dist * 0.12, sceneRadius * 0.08, 0.05);
  trackballGizmo.scale.setScalar(s);
  trackballGizmo.visible = showTrackballInput.checked && Boolean(sceneData);
}

function percentile(sorted, q) {
  if (!sorted.length) return 0;
  const i = Math.min(sorted.length - 1, Math.max(0, Math.floor(q * (sorted.length - 1))));
  return sorted[i];
}

function medianOfCoords(positions, axis) {
  const vals = [];
  for (let i = 0; i < positions.length; i += 3) vals.push(positions[i + axis]);
  vals.sort((a, b) => a - b);
  return percentile(vals, 0.5);
}

/**
 * Drop far outliers that wreck framing / frustum scale.
 * Keep points within max(p95 of camera+inlier cloud, 3 * MAD) from robust center.
 */
function filterOutlierPoints(raw) {
  const pos = raw.points.positions;
  const col = raw.points.colors;
  const lens = raw.points.trackLengths;
  const obs = raw.points.observations;
  const n = raw.points.count;
  if (n === 0) {
    return { ...raw, filteredOut: 0, sceneRadius: 1 };
  }

  const cx = medianOfCoords(pos, 0);
  const cy = medianOfCoords(pos, 1);
  const cz = medianOfCoords(pos, 2);

  const dists = new Float64Array(n);
  for (let i = 0; i < n; i++) {
    dists[i] = Math.hypot(pos[i * 3] - cx, pos[i * 3 + 1] - cy, pos[i * 3 + 2] - cz);
  }
  const sorted = Array.from(dists).sort((a, b) => a - b);
  const med = percentile(sorted, 0.5);
  const absDev = sorted.map((d) => Math.abs(d - med)).sort((a, b) => a - b);
  const mad = percentile(absDev, 0.5) || med * 0.1 || 1e-3;
  const p95 = percentile(sorted, 0.95);
  // Soft cap: keep most of the cloud, cut extreme flyaways.
  const limit = Math.max(p95 * 1.25, med + 4.5 * 1.4826 * mad, 1e-3);

  const keepPos = [];
  const keepCol = [];
  const keepLen = [];
  const keepObs = [];
  let kept = 0;
  for (let i = 0; i < n; i++) {
    if (dists[i] > limit) continue;
    keepPos.push(pos[i * 3], pos[i * 3 + 1], pos[i * 3 + 2]);
    keepCol.push(col[i * 3], col[i * 3 + 1], col[i * 3 + 2]);
    keepLen.push(lens[i]);
    keepObs.push(obs[i]);
    kept += 1;
  }

  // Robust radius from kept points + cameras
  const keptDists = [];
  for (let i = 0; i < kept; i++) {
    keptDists.push(
      Math.hypot(keepPos[i * 3] - cx, keepPos[i * 3 + 1] - cy, keepPos[i * 3 + 2] - cz)
    );
  }
  for (const cam of raw.cameras) {
    keptDists.push(Math.hypot(cam.center[0] - cx, cam.center[1] - cy, cam.center[2] - cz));
  }
  keptDists.sort((a, b) => a - b);
  const sceneRadius = Math.max(percentile(keptDists, 0.9), 1e-3);

  return {
    ...raw,
    points: {
      count: kept,
      positions: keepPos,
      colors: keepCol,
      trackLengths: keepLen,
      observations: keepObs
    },
    summary: {
      ...raw.summary,
      pointCount: kept,
      originalPointCount: n
    },
    filteredOut: n - kept,
    sceneRadius,
    robustCenter: [cx, cy, cz]
  };
}

function autoFrustumScale(radius) {
  // Absolute scale in world units ≈ fraction of scene; slider is a multiplier later.
  return Math.max(0.05, Math.min(2.0, radius * 0.08));
}

function camToWorld(R, C, p) {
  return [
    C[0] + R[0] * p[0] + R[3] * p[1] + R[6] * p[2],
    C[1] + R[1] * p[0] + R[4] * p[1] + R[7] * p[2],
    C[2] + R[2] * p[0] + R[5] * p[1] + R[8] * p[2]
  ];
}

/**
 * Body lines (pyramid + image frame) in viewer frame (S=diag(1,-1,-1)).
 * Axes: image/CV frame — X right, Y down, Z forward (uses Rcv).
 */
function buildFrustumParts(cam, scale) {
  const R = cam.R;
  const Rcv = cam.Rcv || cam.R;
  const C = cam.center;
  const w = cam.width || 1;
  const h = cam.height || 1;
  const f = cam.focal > 0 ? cam.focal : Math.max(w, h);
  const halfW = (0.5 * w * scale) / f;
  const halfH = (0.5 * h * scale) / f;
  const depth = scale;

  const cornersCam = [
    [-halfW, -halfH, -depth],
    [halfW, -halfH, -depth],
    [halfW, halfH, -depth],
    [-halfW, halfH, -depth]
  ];
  const corners = cornersCam.map((p) => camToWorld(R, C, p));
  const body = [];
  function push(arr, a, b) {
    arr.push(a[0], a[1], a[2], b[0], b[1], b[2]);
  }
  for (let i = 0; i < 4; i++) {
    push(body, C, corners[i]);
    push(body, corners[i], corners[(i + 1) % 4]);
  }

  const axisLen = scale * 0.55;
  return {
    body,
    axes: {
      x: [...C, ...camToWorld(Rcv, C, [axisLen, 0, 0])],
      y: [...C, ...camToWorld(Rcv, C, [0, axisLen, 0])],
      z: [...C, ...camToWorld(Rcv, C, [0, 0, axisLen])]
    }
  };
}

function resize() {
  const viewport = canvas.parentElement || canvas;
  // Prefer layout box after reflow (same space used for picking NDC).
  const rect = viewport.getBoundingClientRect();
  const w = Math.max(1, Math.round(rect.width));
  const h = Math.max(1, Math.round(rect.height));
  const pr = Math.min(window.devicePixelRatio || 1, sceneData && sceneData.points.count > 500000 ? 1 : 2);
  if (
    renderer.getPixelRatio() === pr &&
    canvas.width === Math.floor(w * pr) &&
    canvas.height === Math.floor(h * pr) &&
    Math.abs(camera.aspect - w / h) < 1e-6
  ) {
    return;
  }
  renderer.setPixelRatio(pr);
  // CSS keeps #c at 100% of #viewport; do not fight it with inline px styles.
  renderer.setSize(w, h, false);
  camera.aspect = w / h;
  camera.updateProjectionMatrix();
  if (typeof controls.handleResize === 'function') controls.handleResize();
}

let resizeRaf = 0;
function scheduleResize() {
  if (resizeRaf) cancelAnimationFrame(resizeRaf);
  resizeRaf = requestAnimationFrame(() => {
    resizeRaf = 0;
    resize();
  });
}

function disposeObject(obj) {
  if (!obj) return;
  scene.remove(obj);
  obj.traverse((child) => {
    // Three.js sprites share one geometry; disposing it hides every later marker.
    if (child.geometry && !child.isSprite) child.geometry.dispose();
    if (child.material) {
      if (Array.isArray(child.material)) child.material.forEach((m) => m.dispose());
      else child.material.dispose();
    }
  });
}

function clearSceneMeshes() {
  disposeObject(pointsMesh);
  pointsMesh = null;
  disposeObject(frustumBody);
  frustumBody = null;
  disposeObject(frustumAxes);
  frustumAxes = null;
  disposeObject(gcpGroup);
  gcpGroup = null;
  clearHighlight();
}

function clearHighlight() {
  disposeObject(highlightGroup);
  highlightGroup = null;
  pickIndex = -1;
  pickPanel.hidden = true;
  imagePanel.hidden = true;
  obsList.innerHTML = '';
}

function rebuildPoints() {
  if (!sceneData) return;
  const minObs = Number(minObsInput.value);
  const pos = sceneData.points.positions;
  const col = sceneData.points.colors;
  const lens = sceneData.points.trackLengths;
  const n = sceneData.points.count;
  const outPos = new Float32Array(n * 3);
  const outCol = new Float32Array(n * 3);
  const indexBuffer = new Uint32Array(n);
  let cursor = 0;
  for (let i = 0; i < n; i++) {
    if ((lens[i] || 0) < minObs) continue;
    if (editor && editor.deletedSource(i)) continue;
    indexBuffer[cursor] = i;
    outPos[cursor * 3] = pos[i * 3];
    outPos[cursor * 3 + 1] = pos[i * 3 + 1];
    outPos[cursor * 3 + 2] = pos[i * 3 + 2];
    outCol[cursor * 3] = col[i * 3];
    outCol[cursor * 3 + 1] = col[i * 3 + 1];
    outCol[cursor * 3 + 2] = col[i * 3 + 2];
    cursor++;
  }
  visibleIndices = indexBuffer.subarray(0, cursor);
  disposeObject(pointsMesh);
  const geo = new THREE.BufferGeometry();
  geo.setAttribute('position', new THREE.BufferAttribute(outPos, 3));
  geo.setAttribute('color', new THREE.BufferAttribute(outCol, 3));
  geo.setDrawRange(0, cursor);
  pointsMesh = new THREE.Points(
    geo,
    new THREE.PointsMaterial({
      size: Number(pointSizeInput.value),
      vertexColors: true,
      sizeAttenuation: false
    })
  );
  pointsMesh.visible = showPointsInput.checked;
  scene.add(pointsMesh);
}

function rebuildFrustums() {
  if (!sceneData) return;
  disposeObject(frustumBody);
  disposeObject(frustumAxes);

  const userMul = Number(frustumScaleInput.value);
  const scale = autoFrustumScale(sceneRadius) * (userMul / 0.2);

  const body = [];
  const ax = [];
  const ay = [];
  const az = [];
  for (const cam of sceneData.cameras) {
    const parts = buildFrustumParts(cam, scale);
    body.push(...parts.body);
    ax.push(...parts.axes.x);
    ay.push(...parts.axes.y);
    az.push(...parts.axes.z);
  }

  frustumBody = new THREE.LineSegments(
    new THREE.BufferGeometry().setAttribute('position', new THREE.Float32BufferAttribute(body, 3)),
    new THREE.LineBasicMaterial({ color: 0x7eb6ff, transparent: true, opacity: 0.9 })
  );

  frustumAxes = new THREE.Group();
  const mk = (arr, color) =>
    new THREE.LineSegments(
      new THREE.BufferGeometry().setAttribute('position', new THREE.Float32BufferAttribute(arr, 3)),
      new THREE.LineBasicMaterial({ color, linewidth: 2 })
    );
  frustumAxes.add(mk(ax, 0xff5555));
  frustumAxes.add(mk(ay, 0x55dd77));
  frustumAxes.add(mk(az, 0x55aaff));

  const show = showCamerasInput.checked;
  frustumBody.visible = show;
  frustumAxes.visible = show && showAxesInput.checked;
  scene.add(frustumBody);
  scene.add(frustumAxes);
}

function resetView() {
  if (!sceneData) return;
  const c = sceneData.robustCenter
    ? new THREE.Vector3(...sceneData.robustCenter)
    : new THREE.Vector3(
      medianOfCoords(sceneData.points.positions, 0),
      medianOfCoords(sceneData.points.positions, 1),
      medianOfCoords(sceneData.points.positions, 2)
    );
  const r = sceneRadius;
  controls.target.copy(c);
  camera.position.set(c.x + r * 1.5, c.y + r * 0.6, c.z + r * 1.5);
  camera.up.set(0, 1, 0);
  camera.near = Math.max(r / 5000, 0.001);
  camera.far = Math.max(r * 200, 100);
  camera.updateProjectionMatrix();
  controls.maxDistance = r * 50;
  controls.minDistance = r * 0.01;
  controls.update();
}

function showError(msg) {
  if (!msg) {
    errorEl.hidden = true;
    errorEl.textContent = '';
    return;
  }
  errorEl.hidden = false;
  errorEl.textContent = msg;
}

function setPickMode(mode) {
  pickMode = mode;
  for (const btn of document.querySelectorAll('.mode-btn')) {
    btn.classList.toggle('active', btn.dataset.mode === mode);
  }
  if (mode === 'none') {
    hintEl.textContent =
      'MeshLab trackball: LMB rotate · Scroll ×0.9/×1.1 · RMB pan · Double-click point to center';
  } else if (mode === 'point') {
    hintEl.textContent = 'Click a 3D point (track) to inspect observations';
  } else if (mode === 'gcp') {
    hintEl.textContent = 'Click a control point marker to open the editor';
  } else {
    hintEl.textContent = 'Click near a camera frustum / center to select it';
  }
  if (mode === 'none') clearHighlight();
}

function setLoading(on) {
  loadingEl.hidden = !on;
  if (openBtn) openBtn.disabled = on;
  if (on) {
    loadingText.textContent = 'Loading…';
    loadingProgress.value = 0;
  }
}

window.sfmViewer.onLoadProgress((progress) => {
  if (!progress) return;
  loadingText.textContent = `${progress.stage || 'Loading'} · ${progress.percent || 0}%`;
  loadingProgress.value = progress.percent || 0;
});

async function loadDirectory(dir) {
  showError(null);
  pathLabel.textContent = 'Loading…';
  setLoading(true);
  try {
    const result = await window.sfmViewer.load(dir);
    if (!result.ok) {
      showError(result.error);
      pathLabel.textContent = sceneData ? sceneData.root : 'No model loaded';
      return;
    }
    if (!result.scene.points.observations || result.scene.points.count > 500000) {
      const s = result.scene;
      const min = s.summary.bbox.min, max = s.summary.bbox.max;
      const center = min.map((v, i) => (v + max[i]) * 0.5);
      const radius = Math.hypot(max[0] - min[0], max[1] - min[1], max[2] - min[2]) * 0.5;
      sceneData = { ...s, filteredOut: 0, robustCenter: center, sceneRadius: Math.max(radius, 1e-3) };
    } else {
      sceneData = filterOutlierPoints(result.scene);
    }
    filteredOutCount = sceneData.filteredOut || 0;
    sceneRadius = sceneData.sceneRadius || 1;
    cameraById = new Map(sceneData.cameras.map((c) => [c.id, c]));
    if (editor) editor.onSceneLoaded(sceneData, result.session, result.sessionPath);

    pathLabel.textContent = sceneData.root;
    statPoints.textContent = String(sceneData.summary.pointCount);
    statCameras.textContent = String(sceneData.summary.cameraCount);
    statFormat.textContent = sceneData.format;
    statFiltered.textContent =
      filteredOutCount > 0 ? `−${filteredOutCount} outliers` : 'none';

    // Default frustum slider around a sane absolute scale.
    frustumScaleInput.value = '0.2';

    clearSceneMeshes();
    rebuildPoints();
    rebuildGcps();
    rebuildFrustums();
    publishEditorState();
    ensureTrackballGizmo();
    scheduleResize();
    resetView();
  } catch (err) {
    showError(err && err.message ? err.message : String(err));
    pathLabel.textContent = sceneData ? sceneData.root : 'No model loaded';
  } finally {
    setLoading(false);
  }
}

/** World-space Points.threshold that covers ~`pixelRadius` screen pixels at the orbit target. */
function pickWorldThreshold(pixelRadius, canvasHeight) {
  const fov = (camera.fov * Math.PI) / 180;
  const dist = Math.max(camera.position.distanceTo(controls.target), camera.near);
  const worldPerPixel = (2 * dist * Math.tan(fov / 2)) / Math.max(canvasHeight, 1);
  return Math.max(worldPerPixel * pixelRadius, 1e-8);
}

/** @returns {{ index: number, point: THREE.Vector3, pixelDist: number } | null} */
function findNearestVisiblePoint(clientX, clientY, maxPixel = null) {
  if (!pointsMesh || !visibleIndices.length || !sceneData) return null;
  // Keep aspect in sync in case a layout change slipped past observers.
  const rect = canvas.getBoundingClientRect();
  const w = Math.max(rect.width, 1);
  const h = Math.max(rect.height, 1);
  if (Math.abs(camera.aspect - w / h) > 1e-4) {
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
  }
  // Match on-screen point size (sizeAttenuation:false) plus a small click slop.
  const pointPx = Number(pointSizeInput.value) || 3;
  const pixelLimit = maxPixel == null ? Math.max(pointPx * 0.5 + 4, 8) : maxPixel;
  if (visibleIndices.length > 500000) {
    // THREE.Raycaster materializes a hit object for every point near the ray;
    // dense models can generate millions of hits and exhaust renderer memory.
    const localX = clientX - rect.left;
    const localY = clientY - rect.top;
    const pos = sceneData.points.positions;
    const projected = new THREE.Vector3();
    let bestIndex = -1;
    let bestDistance = pixelLimit;
    for (let i = 0; i < visibleIndices.length; i++) {
      const index = visibleIndices[i];
      projected.set(pos[index * 3], pos[index * 3 + 1], pos[index * 3 + 2]).project(camera);
      if (projected.z < -1 || projected.z > 1) continue;
      const dx = (projected.x * 0.5 + 0.5) * w - localX;
      const dy = (-projected.y * 0.5 + 0.5) * h - localY;
      const distance = Math.hypot(dx, dy);
      if (distance < bestDistance) {
        bestDistance = distance;
        bestIndex = index;
      }
    }
    if (bestIndex < 0) return null;
    return {
      index: bestIndex,
      point: new THREE.Vector3(pos[bestIndex * 3], pos[bestIndex * 3 + 1], pos[bestIndex * 3 + 2]),
      pixelDist: bestDistance
    };
  }
  const mouse = new THREE.Vector2(
    ((clientX - rect.left) / w) * 2 - 1,
    -((clientY - rect.top) / h) * 2 + 1
  );
  const raycaster = new THREE.Raycaster();
  // Threshold must shrink when zoomed in; fixed world radius makes pick wildly wrong.
  raycaster.params.Points.threshold = pickWorldThreshold(pixelLimit, h);
  raycaster.setFromCamera(mouse, camera);
  const hits = raycaster.intersectObject(pointsMesh);
  if (!hits.length) return null;

  let best = null;
  let bestPix = Infinity;
  const proj = new THREE.Vector3();
  const localX = clientX - rect.left;
  const localY = clientY - rect.top;
  // Rank by screen distance (not ray depth) — critical when many points share the ray tube.
  for (const hit of hits) {
    proj.copy(hit.point).project(camera);
    if (proj.z < -1 || proj.z > 1) continue;
    const sx = (proj.x * 0.5 + 0.5) * w;
    const sy = (-proj.y * 0.5 + 0.5) * h;
    const d = Math.hypot(sx - localX, sy - localY);
    if (d < bestPix) {
      bestPix = d;
      best = hit;
    }
  }
  if (!best || bestPix > pixelLimit) return null;
  const index = visibleIndices[best.index];
  const pos = sceneData.points.positions;
  return {
    index,
    point: new THREE.Vector3(pos[index * 3], pos[index * 3 + 1], pos[index * 3 + 2]),
    pixelDist: bestPix
  };
}

function setOrbitCenterToPoint(point) {
  const offset = new THREE.Vector3().subVectors(camera.position, controls.target);
  controls.target.copy(point);
  camera.position.copy(point).add(offset);
  controls.update();
}

function pickTrack(clientX, clientY) {
  const hit = findNearestVisiblePoint(clientX, clientY);
  if (!hit) {
    clearHighlight();
    return;
  }
  selectTrack(hit.index);
}

function pickCamera(clientX, clientY) {
  if (!sceneData || !sceneData.cameras.length) return;
  const rect = canvas.getBoundingClientRect();
  const w = Math.max(rect.width, 1);
  const h = Math.max(rect.height, 1);
  if (Math.abs(camera.aspect - w / h) > 1e-4) {
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
  }
  let best = null;
  let bestPix = Infinity;
  const proj = new THREE.Vector3();
  const localX = clientX - rect.left;
  const localY = clientY - rect.top;
  for (const cam of sceneData.cameras) {
    proj.set(cam.center[0], cam.center[1], cam.center[2]).project(camera);
    if (proj.z < -1 || proj.z > 1) continue;
    const sx = (proj.x * 0.5 + 0.5) * w;
    const sy = (-proj.y * 0.5 + 0.5) * h;
    const d = Math.hypot(sx - localX, sy - localY);
    if (d < bestPix) {
      bestPix = d;
      best = cam;
    }
  }
  if (!best || bestPix > 28) {
    clearHighlight();
    return;
  }
  selectCamera(best);
}

function normalizeTrackObs(obs) {
  return (obs || []).map((o) => {
    const imageId = Number(o.imageId != null ? o.imageId : o.image_id);
    return { ...o, imageId, image_id: imageId, u: Number(o.u), v: Number(o.v) };
  });
}

function observationResidualText(cam, xyz, obs) {
  if (!cam || !xyz) return '';
  const r = residual(cam, xyz, obs.u, obs.v);
  if (!r) return '';
  return `  Δ(${r.du.toFixed(2)}, ${r.dv.toFixed(2)}) ${r.err.toFixed(2)} px`;
}

function gcpDisplayXyz(gcp) {
  if (!gcp) return null;
  if (gcp.xyz_recon && gcp.xyz_recon.length === 3) return gcp.xyz_recon;
  const session = editor && editor.getSession();
  if (session && session.aligned && gcp.xyz && gcp.xyz.length === 3) return gcp.xyz;
  return null;
}

function makeGcpTexture(kind, selected) {
  const key = `${kind}:${selected ? 1 : 0}`;
  if (gcpSpriteCache.has(key)) return gcpSpriteCache.get(key);
  const canvasEl = document.createElement('canvas');
  canvasEl.width = 64;
  canvasEl.height = 64;
  const ctx = canvasEl.getContext('2d');
  ctx.clearRect(0, 0, 64, 64);
  const color = kind === 'check' ? '#f5b041' : '#5dade2';
  ctx.lineJoin = 'round';
  ctx.lineCap = 'round';
  ctx.lineWidth = selected ? 7 : 6;
  ctx.strokeStyle = color;
  ctx.beginPath();
  if (kind === 'check') {
    ctx.moveTo(32, 54);
    ctx.lineTo(10, 14);
    ctx.lineTo(54, 14);
  } else {
    ctx.moveTo(32, 10);
    ctx.lineTo(10, 50);
    ctx.lineTo(54, 50);
  }
  ctx.closePath();
  ctx.stroke();
  ctx.fillStyle = color;
  ctx.beginPath();
  ctx.arc(32, 32, selected ? 6.4 : 5.6, 0, Math.PI * 2);
  ctx.fill();
  if (selected) {
    ctx.strokeStyle = '#ffffff';
    ctx.lineWidth = 3;
    ctx.beginPath();
    ctx.arc(32, 32, 12, 0, Math.PI * 2);
    ctx.stroke();
  }
  const tex = new THREE.CanvasTexture(canvasEl);
  tex.needsUpdate = true;
  gcpSpriteCache.set(key, tex);
  return tex;
}

function worldSizeForPixels(worldPos, pixels) {
  const dist = camera.position.distanceTo(worldPos);
  const vFov = (camera.fov * Math.PI) / 180;
  const worldHeight = 2 * Math.tan(vFov / 2) * Math.max(dist, 1e-6);
  const viewH = Math.max(canvas.clientHeight, 1);
  return worldHeight * (pixels / viewH);
}

function syncGcpSprites() {
  if (!gcpGroup) return;
  for (const sprite of gcpGroup.children) {
    const scale = worldSizeForPixels(sprite.position, GCP_MARK_PX);
    sprite.scale.set(scale, scale, 1);
  }
  syncGcpLabels();
}

function nearestGcpAt(clientX, clientY, maxPix) {
  const session = editor && editor.getSession();
  if (!session) return null;
  const rect = canvas.getBoundingClientRect();
  const w = Math.max(rect.width, 1);
  const h = Math.max(rect.height, 1);
  let best = null;
  let bestPix = maxPix;
  const proj = new THREE.Vector3();
  for (const gcp of session.control_points || []) {
    const xyz = gcpDisplayXyz(gcp);
    if (!xyz) continue;
    proj.set(xyz[0], xyz[1], xyz[2]).project(camera);
    if (proj.z < -1 || proj.z > 1) continue;
    const sx = (proj.x * 0.5 + 0.5) * w;
    const sy = (-proj.y * 0.5 + 0.5) * h;
    const d = Math.hypot(sx - (clientX - rect.left), sy - (clientY - rect.top));
    if (d < bestPix) {
      bestPix = d;
      best = { gcp, sx, sy };
    }
  }
  return best;
}

function syncGcpLabels() {
  if (!gcpLabelsEl) return;
  const show = !showGcpsInput || showGcpsInput.checked;
  gcpLabelsEl.innerHTML = '';
  if (!show || !gcpGroup || !gcpGroup.visible) return;
  const session = editor && editor.getSession();
  const selection = editor && editor.getSelection();
  if (!session) return;
  const rect = canvas.getBoundingClientRect();
  const w = Math.max(rect.width, 1);
  const h = Math.max(rect.height, 1);
  const proj = new THREE.Vector3();
  for (const gcp of session.control_points || []) {
    const selected = selection && selection.kind === 'gcp' && Number(selection.id) === Number(gcp.id);
    const hovered = hoverGcpId != null && Number(hoverGcpId) === Number(gcp.id);
    if (!selected && !hovered) continue;
    const xyz = gcpDisplayXyz(gcp);
    if (!xyz) continue;
    proj.set(xyz[0], xyz[1], xyz[2]).project(camera);
    if (proj.z < -1 || proj.z > 1) continue;
    const label = document.createElement('div');
    label.className = 'gcp-label';
    label.textContent = gcp.name || `GCP_${gcp.id}`;
    label.style.left = `${(proj.x * 0.5 + 0.5) * w}px`;
    label.style.top = `${(-proj.y * 0.5 + 0.5) * h}px`;
    gcpLabelsEl.appendChild(label);
  }
}

function rebuildGcps() {
  if (gcpGroup) scene.remove(gcpGroup);
  gcpGroup = new THREE.Group();
  const session = editor && editor.getSession();
  const selection = editor && editor.getSelection();
  if (session) {
    for (const gcp of session.control_points || []) {
      const xyz = gcpDisplayXyz(gcp);
      if (!xyz) continue;
      const selected = selection && selection.kind === 'gcp' && Number(selection.id) === Number(gcp.id);
      const material = new THREE.SpriteMaterial({
        map: makeGcpTexture(gcp.type === 'check' ? 'check' : 'gcp', selected),
        depthTest: false,
        transparent: true
      });
      const sprite = new THREE.Sprite(material);
      sprite.position.set(xyz[0], xyz[1], xyz[2]);
      sprite.renderOrder = 10;
      sprite.userData.gcpId = gcp.id;
      gcpGroup.add(sprite);
    }
  }
  gcpGroup.visible = !showGcpsInput || showGcpsInput.checked;
  scene.add(gcpGroup);
  syncGcpSprites();
}

async function publishEditorState() {
  if (!editor) return;
  const cameras = sceneData ? sceneData.cameras : [];
  await window.sfmViewer.publishGcpEditor({
    selection: editor.getSelection(),
    session: editor.getSession(),
    cameras
  });
}

async function showEditorSelection(sel) {
  if (!editor || !sceneData || !sel) return;
  if (sel.kind === 'tie-src') {
    await selectTrack(Number(sel.id));
    return;
  }
  const session = editor.getSession();
  const gcp = session && (session.control_points || []).find((g) => Number(g.id) === Number(sel.id));
  const obs = normalizeTrackObs(gcp ? gcp.observations : []);
  const xyz = gcpDisplayXyz(gcp);
  selectedTrackObservations = obs;
  pickPanel.hidden = false;
  pickTitle.textContent = 'Selected control point';
  pickInfo.textContent = xyz
    ? `${gcp ? gcp.name || gcp.id : sel.id} · (${xyz[0].toFixed(3)}, ${xyz[1].toFixed(3)}, ${xyz[2].toFixed(3)}) · ${obs.length} obs`
    : `${gcp ? gcp.name || gcp.id : sel.id} · ${obs.length} obs`;
  obsList.innerHTML = '';
  obsList.hidden = true;
  imagePanel.hidden = true;
  rebuildGcps();
  publishTrackToGallery(sel.id, xyz || [0, 0, 0], obs, 'gcp');
  if (!editor.isApplyingRemote || !editor.isApplyingRemote()) {
    await window.sfmViewer.openGcpEditor();
    await publishEditorState();
  }
}

async function selectTrack(pointIndex) {
  clearHighlight();
  pickIndex = pointIndex;
  selectedTrackObservations = normalizeTrackObs(
    sceneData.points.observations
      ? (sceneData.points.observations[pointIndex] || [])
      : await window.sfmViewer.getTrack(pointIndex)
  );
  if (pickIndex !== pointIndex || !sceneData) return;
  const pos = sceneData.points.positions;
  const px = pos[pointIndex * 3];
  const py = pos[pointIndex * 3 + 1];
  const pz = pos[pointIndex * 3 + 2];
  const obs = selectedTrackObservations;
  const xyz = [px, py, pz];

  highlightGroup = new THREE.Group();
  const ptGeo = new THREE.BufferGeometry();
  ptGeo.setAttribute('position', new THREE.Float32BufferAttribute([px, py, pz], 3));
  highlightGroup.add(
    new THREE.Points(
      ptGeo,
      new THREE.PointsMaterial({
        color: 0xffe066,
        size: Number(pointSizeInput.value) * 2.5,
        sizeAttenuation: false
      })
    )
  );

  const linePos = [];
  for (const o of obs) {
    const cam = cameraById.get(o.imageId);
    if (!cam) continue;
    linePos.push(px, py, pz, cam.center[0], cam.center[1], cam.center[2]);
  }
  if (linePos.length) {
    highlightGroup.add(
      new THREE.LineSegments(
        new THREE.BufferGeometry().setAttribute(
          'position',
          new THREE.Float32BufferAttribute(linePos, 3)
        ),
        new THREE.LineBasicMaterial({ color: 0xff9f43 })
      )
    );
  }
  scene.add(highlightGroup);

  pickPanel.hidden = false;
  pickTitle.textContent = 'Selected track';
  pickInfo.textContent = `Track #${pointIndex} · (${px.toFixed(3)}, ${py.toFixed(3)}, ${pz.toFixed(3)}) · ${obs.length} obs`;
  obsList.hidden = false;
  obsList.innerHTML = '';
  obs.forEach((o, i) => {
    const cam = cameraById.get(o.imageId);
    const li = document.createElement('li');
    li.textContent = `${cam ? cam.name : `image ${o.imageId}`}  (${o.u.toFixed(1)}, ${o.v.toFixed(1)})${observationResidualText(cam, xyz, o)}`;
    li.addEventListener('click', () => {
      [...obsList.children].forEach((el) => el.classList.remove('active'));
      li.classList.add('active');
      showObservation(cam, o, xyz);
    });
    obsList.appendChild(li);
    if (i === 0 && cam) {
      li.classList.add('active');
      showObservation(cam, o, xyz);
    }
  });

  publishTrackToGallery(pointIndex, xyz, obs, 'tie');
}

function buildGalleryPayload(trackId, xyz, obs, kind) {
  return {
    trackId,
    xyz,
    kind: kind || 'tie',
    observations: obs.map((o) => {
      const cam = cameraById.get(o.imageId);
      const item = {
        imageId: o.imageId,
        name: cam ? cam.name : `image_${o.imageId}`,
        u: o.u,
        v: o.v,
        width: cam ? cam.width : 0,
        height: cam ? cam.height : 0,
        kind: kind || 'tie'
      };
      if (cam && xyz) {
        const r = residual(cam, xyz, o.u, o.v);
        if (r) {
          item.predU = r.predU;
          item.predV = r.predV;
          item.du = r.du;
          item.dv = r.dv;
          item.err = r.err;
        }
      }
      return item;
    })
  };
}

async function publishTrackToGallery(trackId, xyz, obs, kind) {
  const payload = buildGalleryPayload(trackId, xyz, obs, kind);
  await window.sfmViewer.publishTrackGallery(payload);
}

function selectCamera(cam) {
  clearHighlight();
  highlightGroup = new THREE.Group();

  const userMul = Number(frustumScaleInput.value);
  const scale = autoFrustumScale(sceneRadius) * (userMul / 0.2);
  const parts = buildFrustumParts(cam, scale * 1.15);

  highlightGroup.add(
    new THREE.LineSegments(
      new THREE.BufferGeometry().setAttribute(
        'position',
        new THREE.Float32BufferAttribute(parts.body, 3)
      ),
      new THREE.LineBasicMaterial({ color: 0xff8c42 })
    )
  );

  scene.add(highlightGroup);

  pickPanel.hidden = false;
  imagePanel.hidden = true;
  pickTitle.textContent = 'Selected camera';
  pickInfo.textContent = `${cam.name} · id ${cam.id} · ${cam.width}×${cam.height}`;
  obsList.hidden = false;
  obsList.innerHTML = '';
  const li = document.createElement('li');
  li.textContent = `Center (${cam.center.map((v) => v.toFixed(3)).join(', ')})`;
  obsList.appendChild(li);
}

async function showObservation(cam, obs, xyz) {
  if (!cam) {
    imagePanel.hidden = true;
    return;
  }
  const url = await window.sfmViewer.resolveImage(cam.name);
  if (!url) {
    imagePanel.hidden = false;
    obsImage.removeAttribute('src');
    showError(`Image not found: ${cam.name}`);
    return;
  }
  showError(null);
  imagePanel.hidden = false;
  const pred = xyz ? residual(cam, xyz, obs.u, obs.v) : null;
  obsImage.onload = () => drawCrosshair(obs.u, obs.v, cam.width, cam.height, pred);
  obsImage.src = url;
}

function drawCrosshair(u, v, imgW, imgH, pred) {
  const wrap = document.getElementById('imageWrap');
  const w = wrap.clientWidth;
  const h = obsImage.clientHeight || wrap.clientHeight;
  crosshair.width = w;
  crosshair.height = h;
  const ctx = crosshair.getContext('2d');
  ctx.clearRect(0, 0, w, h);
  if (!imgW || !imgH) return;
  const sx = (u / imgW) * w;
  const sy = (v / imgH) * h;
  ctx.strokeStyle = '#ffe066';
  ctx.lineWidth = 1.5;
  ctx.beginPath();
  ctx.moveTo(sx - 12, sy);
  ctx.lineTo(sx + 12, sy);
  ctx.moveTo(sx, sy - 12);
  ctx.lineTo(sx, sy + 12);
  ctx.stroke();
  ctx.beginPath();
  ctx.arc(sx, sy, 6, 0, Math.PI * 2);
  ctx.stroke();
  if (pred) {
    const px = (pred.predU / imgW) * w;
    const py = (pred.predV / imgH) * h;
    ctx.strokeStyle = '#7dcea0';
    ctx.beginPath();
    ctx.moveTo(px - 8, py);
    ctx.lineTo(px + 8, py);
    ctx.moveTo(px, py - 8);
    ctx.lineTo(px, py + 8);
    ctx.stroke();
    ctx.strokeStyle = '#ff8a80';
    ctx.beginPath();
    ctx.moveTo(sx, sy);
    ctx.lineTo(px, py);
    ctx.stroke();
  }
}

function animate() {
  requestAnimationFrame(animate);
  controls.update();
  syncTrackballGizmo();
  syncGcpSprites();
  renderer.render(scene, camera);
}

window.addEventListener('resize', scheduleResize);
if (typeof ResizeObserver !== 'undefined') {
  const viewportEl = document.getElementById('viewport');
  if (viewportEl) {
    new ResizeObserver(() => scheduleResize()).observe(viewportEl);
  }
}
minObsInput.addEventListener('input', () => {
  minObsVal.textContent = minObsInput.value;
  rebuildPoints();
});
pointSizeInput.addEventListener('input', () => {
  if (pointsMesh) pointsMesh.material.size = Number(pointSizeInput.value);
});
frustumScaleInput.addEventListener('input', rebuildFrustums);
showPointsInput.addEventListener('change', () => {
  if (pointsMesh) pointsMesh.visible = showPointsInput.checked;
});
if (showGcpsInput) {
  showGcpsInput.addEventListener('change', () => {
    if (gcpGroup) gcpGroup.visible = showGcpsInput.checked;
    syncGcpLabels();
  });
}
showCamerasInput.addEventListener('change', () => {
  const show = showCamerasInput.checked;
  if (frustumBody) frustumBody.visible = show;
  if (frustumAxes) frustumAxes.visible = show && showAxesInput.checked;
});
showAxesInput.addEventListener('change', () => {
  if (frustumAxes) frustumAxes.visible = showCamerasInput.checked && showAxesInput.checked;
});
showTrackballInput.addEventListener('change', () => {
  if (trackballGizmo) trackballGizmo.visible = showTrackballInput.checked && Boolean(sceneData);
});
trackGalleryBtn.addEventListener('click', async () => {
  await window.sfmViewer.openTrackGallery();
  if (pickIndex >= 0 && sceneData) {
    const pos = sceneData.points.positions;
    const obs = selectedTrackObservations;
    await publishTrackToGallery(
      pickIndex,
      [pos[pickIndex * 3], pos[pickIndex * 3 + 1], pos[pickIndex * 3 + 2]],
      obs
    );
  }
});
document.getElementById('resetBtn').addEventListener('click', resetView);
openBtn.addEventListener('click', async () => {
  const dir = await window.sfmViewer.openDirectory();
  if (dir) await loadDirectory(dir);
});
document.getElementById('imagesBtn').addEventListener('click', async () => {
  const root = await window.sfmViewer.chooseImagesRoot();
  setImagesLabel(root);
});
document.getElementById('imagesClearBtn').addEventListener('click', async () => {
  await window.sfmViewer.clearImagesRoot();
  setImagesLabel(null);
});
for (const btn of document.querySelectorAll('.mode-btn')) {
  btn.addEventListener('click', () => setPickMode(btn.dataset.mode));
}

let down = null;
canvas.addEventListener('pointerdown', (e) => {
  down = { x: e.clientX, y: e.clientY, button: e.button };
});
canvas.addEventListener('pointermove', (e) => {
  const hit = nearestGcpAt(e.clientX, e.clientY, 14);
  const nextId = hit ? hit.gcp.id : null;
  if (Number(nextId) !== Number(hoverGcpId) && !(nextId == null && hoverGcpId == null)) {
    hoverGcpId = nextId;
    syncGcpLabels();
  }
});
canvas.addEventListener('pointerleave', () => {
  if (hoverGcpId != null) {
    hoverGcpId = null;
    syncGcpLabels();
  }
});
canvas.addEventListener('pointerup', (e) => {
  if (!down || down.button !== 0) {
    down = null;
    return;
  }
  const dx = e.clientX - down.x;
  const dy = e.clientY - down.y;
  down = null;
  if (Math.hypot(dx, dy) >= 6) return;
  if (pickMode === 'point') pickTrack(e.clientX, e.clientY);
  else if (pickMode === 'camera') pickCamera(e.clientX, e.clientY);
  else if (pickMode === 'gcp') pickGcp(e.clientX, e.clientY);
});

canvas.addEventListener('dblclick', (e) => {
  if (pickMode !== 'none') return;
  e.preventDefault();
  const hit = findNearestVisiblePoint(e.clientX, e.clientY, 20);
  if (!hit) return;
  setOrbitCenterToPoint(hit.point);
});

scheduleResize();
setPickMode('none');
animate();

function pickGcp(clientX, clientY) {
  const hit = nearestGcpAt(clientX, clientY, 14);
  if (hit) editor.selectGcp(hit.gcp.id, true);
}

editor = createEditor({
  getScene: () => sceneData,
  loadDirectory,
  rebuildPoints,
  showError,
  onEditorSelection: (sel) => {
    showEditorSelection(sel);
  },
  onSessionChanged: () => {
    rebuildGcps();
  }
});

(async () => {
  const root = await window.sfmViewer.getImagesRoot();
  setImagesLabel(root);
  const initial = await window.sfmViewer.getInitialPath();
  if (initial) await loadDirectory(initial);
})();
