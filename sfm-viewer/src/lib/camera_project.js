/** COLMAP / OpenCV camera projection used by the measurement editor. */

export function cameraIntrinsics(cam) {
  const model = cam.model || 'PINHOLE';
  const p = Array.isArray(cam.params) ? cam.params : [];
  const width = cam.width || 1;
  const height = cam.height || 1;
  let fx = cam.focal || 1;
  let fy = cam.focal || 1;
  let cx = cam.cx != null ? cam.cx : 0.5 * width;
  let cy = cam.cy != null ? cam.cy : 0.5 * height;
  let k1 = 0, k2 = 0, p1 = 0, p2 = 0, k3 = 0;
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
  return { model, width, height, fx, fy, cx, cy, k1, k2, k3, p1, p2 };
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

export function undistortPixel(u, v, cam) {
  const K = cameraIntrinsics(cam);
  let x = (u - K.cx) / K.fx;
  let y = (v - K.cy) / K.fy;
  for (let i = 0; i < 8; i++) {
    const [xd, yd] = distortOpenCV(x, y, K);
    x -= xd - (u - K.cx) / K.fx;
    y -= yd - (v - K.cy) / K.fy;
  }
  return [x, y];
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
  if (!(zc > 1e-9)) return null;
  const [xd, yd] = distortOpenCV(xc / zc, yc / zc, K);
  const u = K.fx * xd + K.cx;
  const v = K.fy * yd + K.cy;
  if (u < -0.05 * K.width || v < -0.05 * K.height || u > 1.05 * K.width || v > 1.05 * K.height) {
    return { u, v, depth: zc, inside: false };
  }
  return { u, v, depth: zc, inside: true };
}

export function pixelRay(cam, u, v) {
  const [x, y] = undistortPixel(u, v, cam);
  const R = cam.Rcv;
  // Camera ray in world: R^T * [x,y,1]
  const rx = R[0] * x + R[3] * y + R[6];
  const ry = R[1] * x + R[4] * y + R[7];
  const rz = R[2] * x + R[5] * y + R[8];
  const n = Math.hypot(rx, ry, rz) || 1;
  return [rx / n, ry / n, rz / n];
}

export function estimateDepth(cam, u, v, positions, maxSamples = 4000) {
  if (!positions || !positions.length) return null;
  const count = Math.floor(positions.length / 3);
  const step = Math.max(1, Math.floor(count / maxSamples));
  let best = null;
  let bestScore = Infinity;
  for (let i = 0; i < count; i += step) {
    const xyz = [positions[i * 3], positions[i * 3 + 1], positions[i * 3 + 2]];
    const proj = projectWorld(cam, xyz);
    if (!proj || !proj.inside) continue;
    const d = Math.hypot(proj.u - u, proj.v - v);
    if (d < bestScore) {
      bestScore = d;
      best = proj.depth;
    }
  }
  if (best == null || bestScore > 40) {
    // Fallback: median depth of sampled points in front of the camera.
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
      angle = (Math.acos(Math.min(1, Math.max(-1, dot))) * 180) / Math.PI;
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
  const du = proj.u - u;
  const dv = proj.v - v;
  return { du, dv, err: Math.hypot(du, dv), predU: proj.u, predV: proj.v };
}
