/** COLMAP / OpenCV camera projection used by the measurement editor. */

const PI = Math.PI;
const FISHEYE_THETA_MAX = PI / 2 - 1e-9;

export function cameraIntrinsics(cam) {
  const model = cam.model || 'PINHOLE';
  const p = Array.isArray(cam.params) ? cam.params : [];
  const width = cam.width || 1;
  const height = cam.height || 1;
  let fx = cam.focal || 1;
  let fy = cam.focal || 1;
  let cx = cam.cx != null ? cam.cx : 0.5 * width;
  let cy = cam.cy != null ? cam.cy : 0.5 * height;
  let k1 = 0, k2 = 0, p1 = 0, p2 = 0, k3 = 0, k4 = 0;
  if (model === 'EQUIRECTANGULAR') {
    return { model, width, height, fx: 1, fy: 1, cx: 0.5 * width, cy: 0.5 * height, k1, k2, k3, k4, p1, p2 };
  }
  if (model === 'SIMPLE_PINHOLE') {
    fx = fy = p[0] || fx;
    cx = p[1] != null ? p[1] : cx;
    cy = p[2] != null ? p[2] : cy;
  } else if (model === 'PINHOLE') {
    fx = p[0] || fx;
    fy = p[1] || fy;
    cx = p[2] != null ? p[2] : cx;
    cy = p[3] != null ? p[3] : cy;
  } else if (model === 'SIMPLE_RADIAL' || model === 'SIMPLE_RADIAL_FISHEYE') {
    fx = fy = p[0] || fx;
    cx = p[1] != null ? p[1] : cx;
    cy = p[2] != null ? p[2] : cy;
    k1 = p[3] || 0;
  } else if (model === 'RADIAL' || model === 'RADIAL_FISHEYE') {
    fx = fy = p[0] || fx;
    cx = p[1] != null ? p[1] : cx;
    cy = p[2] != null ? p[2] : cy;
    k1 = p[3] || 0;
    k2 = p[4] || 0;
  } else if (model === 'OPENCV_FISHEYE') {
    fx = p[0] || fx;
    fy = p[1] || fy;
    cx = p[2] != null ? p[2] : cx;
    cy = p[3] != null ? p[3] : cy;
    k1 = p[4] || 0;
    k2 = p[5] || 0;
    k3 = p[6] || 0;
    k4 = p[7] || 0;
  } else {
    fx = p[0] || fx;
    fy = p[1] || fy;
    cx = p[2] != null ? p[2] : cx;
    cy = p[3] != null ? p[3] : cy;
    k1 = p[4] || 0;
    k2 = p[5] || 0;
    p1 = p[6] || 0;
    p2 = p[7] || 0;
    k3 = p[8] || 0;
  }
  return { model, width, height, fx, fy, cx, cy, k1, k2, k3, k4, p1, p2 };
}

function isFisheye(K) {
  return K.model === 'OPENCV_FISHEYE';
}

function isEquirectangular(K) {
  return K.model === 'EQUIRECTANGULAR';
}

function distortOpenCV(x, y, K) {
  const r2 = x * x + y * y;
  const r4 = r2 * r2;
  const r6 = r4 * r2;
  const radial = 1 + K.k1 * r2 + K.k2 * r4 + K.k3 * r6;
  const xd = x * radial + 2 * K.p1 * x * y + K.p2 * (r2 + 2 * x * x);
  const yd = y * radial + K.p1 * (r2 + 2 * y * y) + 2 * K.p2 * x * y;
  return [xd, yd];
}

function fisheyeThetaDistorted(theta, K) {
  const t2 = theta * theta;
  const t4 = t2 * t2;
  const t6 = t4 * t2;
  const t8 = t4 * t4;
  return theta * (1 + K.k1 * t2 + K.k2 * t4 + K.k3 * t6 + K.k4 * t8);
}

function fisheyeThetaFromDistorted(thetaD, K) {
  let lo = 0;
  let hi = FISHEYE_THETA_MAX;
  for (let i = 0; i < 40; i++) {
    const mid = 0.5 * (lo + hi);
    if (fisheyeThetaDistorted(mid, K) < thetaD) lo = mid;
    else hi = mid;
  }
  const theta = 0.5 * (lo + hi);
  if (Math.abs(fisheyeThetaDistorted(theta, K) - thetaD) > 1e-8) return null;
  return theta;
}

function equirectPixelToBearing(u, v, K) {
  if (u < 0 || u >= K.width || v < 0 || v >= K.height) return null;
  const longitude = 2 * PI * ((u + 0.5) / K.width - 0.5);
  const latitude = PI * (0.5 - (v + 0.5) / K.height);
  const cosLat = Math.cos(latitude);
  return [cosLat * Math.sin(longitude), -Math.sin(latitude), cosLat * Math.cos(longitude)];
}

function equirectBearingToPixel(bearing, K) {
  const n = Math.hypot(bearing[0], bearing[1], bearing[2]);
  if (!(n > 0)) return null;
  const x = bearing[0] / n;
  const y = bearing[1] / n;
  const z = bearing[2] / n;
  const horizontal = Math.hypot(x, z);
  if (horizontal <= 1e-12) return null;
  const longitude = Math.atan2(x, z);
  const latitude = Math.atan2(-y, horizontal);
  let u = K.width * (longitude / (2 * PI) + 0.5) - 0.5;
  u = ((u + 0.5) % K.width + K.width) % K.width - 0.5;
  if (u < 0) u += K.width;
  const v = K.height * (0.5 - latitude / PI) - 0.5;
  return [u, v];
}

function cameraPointToPixel(K, xc, yc, zc) {
  if (isEquirectangular(K)) return equirectBearingToPixel([xc, yc, zc], K);
  if (isFisheye(K)) {
    const rho = Math.hypot(xc, yc);
    if (rho < 1e-12) {
      if (!(zc > 1e-12)) return null;
      return [K.cx, K.cy];
    }
    const theta = Math.atan2(rho, zc);
    if (!(theta >= 0) || theta > FISHEYE_THETA_MAX + 1e-12) return null;
    const thetaD = fisheyeThetaDistorted(theta, K);
    if (!(thetaD >= 0) || !Number.isFinite(thetaD)) return null;
    return [K.fx * xc / rho * thetaD + K.cx, K.fy * yc / rho * thetaD + K.cy];
  }
  if (!(zc > 1e-9)) return null;
  const [xd, yd] = distortOpenCV(xc / zc, yc / zc, K);
  return [K.fx * xd + K.cx, K.fy * yd + K.cy];
}

export function undistortPixel(u, v, cam) {
  const K = cameraIntrinsics(cam);
  if (isEquirectangular(K) || isFisheye(K)) {
    const bearing = pixelToCameraBearing(u, v, K);
    if (!bearing || !(bearing[2] > 1e-12)) return [NaN, NaN];
    return [bearing[0] / bearing[2], bearing[1] / bearing[2]];
  }
  let x = (u - K.cx) / K.fx;
  let y = (v - K.cy) / K.fy;
  for (let i = 0; i < 8; i++) {
    const [xd, yd] = distortOpenCV(x, y, K);
    x -= xd - (u - K.cx) / K.fx;
    y -= yd - (v - K.cy) / K.fy;
  }
  return [x, y];
}

function pixelToCameraBearing(u, v, K) {
  if (isEquirectangular(K)) return equirectPixelToBearing(u, v, K);
  if (isFisheye(K)) {
    const xd = (u - K.cx) / K.fx;
    const yd = (v - K.cy) / K.fy;
    const thetaD = Math.hypot(xd, yd);
    const theta = fisheyeThetaFromDistorted(thetaD, K);
    if (theta == null) return null;
    if (thetaD < 1e-12) return [0, 0, 1];
    const scale = Math.sin(theta) / thetaD;
    return [xd * scale, yd * scale, Math.cos(theta)];
  }
  const [x, y] = undistortPixel(u, v, camFromK(K));
  const n = Math.hypot(x, y, 1) || 1;
  return [x / n, y / n, 1 / n];
}

function camFromK(K) {
  return {
    model: K.model,
    width: K.width,
    height: K.height,
    params: [K.fx, K.fy, K.cx, K.cy, K.k1, K.k2, K.p1, K.p2, K.k3],
    focal: K.fx,
    cx: K.cx,
    cy: K.cy
  };
}

function wrapDeltaU(K, du) {
  if (!isEquirectangular(K) || !(K.width > 0)) return du;
  const period = K.width;
  return du - period * Math.round(du / period);
}

function pixelResidual(K, predU, predV, u, v) {
  return Math.hypot(wrapDeltaU(K, predU - u), predV - v);
}

function insideImage(K, u, v, margin) {
  if (v < -margin * K.height || v > (1 + margin) * K.height) return false;
  if (isEquirectangular(K)) return true;
  return u >= -margin * K.width && u <= (1 + margin) * K.width;
}

export function projectWorld(cam, xyz) {
  const K = cameraIntrinsics(cam);
  const R = cam.Rcv;
  const C = cam.center;
  if (!R || !C) return null;
  const dx = xyz[0] - C[0];
  const dy = xyz[1] - C[1];
  const dz = xyz[2] - C[2];
  const xc = R[0] * dx + R[1] * dy + R[2] * dz;
  const yc = R[3] * dx + R[4] * dy + R[5] * dz;
  const zc = R[6] * dx + R[7] * dy + R[8] * dz;
  const pixel = cameraPointToPixel(K, xc, yc, zc);
  if (!pixel) return null;
  const [u, v] = pixel;
  let depth = zc;
  if (isFisheye(K) || isEquirectangular(K)) {
    const n = Math.hypot(dx, dy, dz);
    depth = n > 0 ? n : zc;
  }
  return { u, v, depth, inside: insideImage(K, u, v, 0.05) };
}

export function pixelRay(cam, u, v) {
  const K = cameraIntrinsics(cam);
  const bearing = pixelToCameraBearing(u, v, K);
  if (!bearing) return [NaN, NaN, NaN];
  const R = cam.Rcv;
  const rx = R[0] * bearing[0] + R[3] * bearing[1] + R[6] * bearing[2];
  const ry = R[1] * bearing[0] + R[4] * bearing[1] + R[7] * bearing[2];
  const rz = R[2] * bearing[0] + R[5] * bearing[1] + R[8] * bearing[2];
  const n = Math.hypot(rx, ry, rz) || 1;
  return [rx / n, ry / n, rz / n];
}

export function estimateDepth(cam, u, v, positions, maxSamples = 4000) {
  if (!positions || !positions.length) return null;
  const K = cameraIntrinsics(cam);
  const count = Math.floor(positions.length / 3);
  const step = Math.max(1, Math.floor(count / maxSamples));
  let best = null;
  let bestScore = Infinity;
  for (let i = 0; i < count; i += step) {
    const xyz = [positions[i * 3], positions[i * 3 + 1], positions[i * 3 + 2]];
    const proj = projectWorld(cam, xyz);
    if (!proj || !insideImage(K, proj.u, proj.v, 0)) continue;
    const d = pixelResidual(K, proj.u, proj.v, u, v);
    if (d < bestScore) {
      bestScore = d;
      best = proj.depth;
    }
  }
  if (best == null || bestScore > 40) {
    const depths = [];
    for (let i = 0; i < count; i += step) {
      const xyz = [positions[i * 3], positions[i * 3 + 1], positions[i * 3 + 2]];
      const proj = projectWorld(cam, xyz);
      if (proj && proj.depth > 0) depths.push(proj.depth);
    }
    if (!depths.length) return null;
    depths.sort((a, b) => a - b);
    best = depths[Math.floor(depths.length / 2)];
  }
  const ray = pixelRay(cam, u, v);
  if (!Number.isFinite(ray[0])) return null;
  return {
    depth: best,
    xyz: [cam.center[0] + ray[0] * best, cam.center[1] + ray[1] * best, cam.center[2] + ray[2] * best],
    pixelError: bestScore
  };
}

export function candidateImages(cameras, xyz, currentId) {
  const current = cameras.find((c) => c.id === currentId);
  const out = [];
  for (const cam of cameras) {
    const proj = projectWorld(cam, xyz);
    if (!proj || !proj.inside) continue;
    let angle = 0;
    if (current) {
      const a = [xyz[0] - current.center[0], xyz[1] - current.center[1], xyz[2] - current.center[2]];
      const b = [xyz[0] - cam.center[0], xyz[1] - cam.center[1], xyz[2] - cam.center[2]];
      const na = Math.hypot(a[0], a[1], a[2]) || 1;
      const nb = Math.hypot(b[0], b[1], b[2]) || 1;
      const dot = (a[0] * b[0] + a[1] * b[1] + a[2] * b[2]) / (na * nb);
      angle = (Math.acos(Math.min(1, Math.max(-1, dot))) * 180) / PI;
    }
    out.push({
      imageId: cam.id,
      name: cam.name,
      u: proj.u,
      v: proj.v,
      angle,
      current: cam.id === currentId
    });
  }
  out.sort((a, b) => Number(b.current) - Number(a.current) || b.angle - a.angle);
  return out;
}

export function residual(cam, xyz, u, v) {
  const proj = projectWorld(cam, xyz);
  if (!proj) return null;
  const K = cameraIntrinsics(cam);
  const du = wrapDeltaU(K, proj.u - u);
  const dv = proj.v - v;
  return { du, dv, err: Math.hypot(du, dv), predU: proj.u, predV: proj.v };
}
