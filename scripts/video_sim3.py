"""Align overlapping calibrated camera tracks in a common monocular gauge."""
from dataclasses import dataclass
import math

import cv2
import numpy as np


def rotation_mean(matrices):
    u, _, vt = np.linalg.svd(np.mean(matrices, axis=0))
    u[:, -1] *= np.linalg.det(u @ vt)
    return u @ vt


@dataclass
class Sim3:
    scale: float
    rotation: np.ndarray
    shift: np.ndarray

    def apply(self, points):
        return self.scale * (points @ self.rotation.T) + self.shift

    def compose(self, other):
        return Sim3(self.scale * other.scale, self.rotation @ other.rotation,
                    self.apply(other.shift))

    def inverse(self):
        return Sim3(1 / self.scale, self.rotation.T,
                    -self.rotation.T @ self.shift / self.scale)


def fit(left, right):
    shared = sorted(left.keys() & right.keys())
    result = fit_shared(left, right, shared)
    if result or len(shared) < 48:
        return result
    # A local map can drift near a turn. Keep the longest consistent run,
    # requiring a stricter fit if only a fraction of the overlap is usable.
    for width in (len(shared)//2, len(shared)//4):
        if width < 24:
            break
        runs = [fit_shared(left, right, shared[i:i+width])
                for i in range(0, len(shared)-width+1, max(1, width//4))]
        good = [r for r in runs if r and r[4] < .06 and r[3] >= .8*width]
        if good:
            return min(good, key=lambda r: r[4])
    return None


def fit_shared(left, right, shared):
    """Return right-to-left similarity. Camera orientations constrain straight corridors."""
    if len(shared) < 12:
        return None

    def arrays(track):
        return (np.array([track[i]["C"] for i in shared], float),
                np.array([track[i]["R"] for i in shared], float).reshape(-1, 3, 3))

    x, a = arrays(left)
    y, b = arrays(right)
    q = a.transpose(0, 2, 1) @ b
    if not all(np.isfinite(v).all() for v in (x, y, q)):
        return None
    # Absolute distances have arbitrary monocular scale. Judge baseline
    # relative to each map's own extent and floating point resolution.
    for track, overlap in ((left, x), (right, y)):
        full = np.array([v["C"] for v in track.values()])
        extent = np.linalg.norm(np.ptp(full, axis=0))
        noise = 64*np.spacing(np.max(np.abs(full)))
        if np.linalg.norm(np.ptp(overlap, axis=0)) <= max(1.e-4*extent, noise):
            return None
    rot = rotation_mean([np.median(q, axis=0)])
    angular = np.linalg.norm(q-rot, axis=(1, 2)) < .12
    if angular.sum() < max(12, .6*len(x)):
        return None
    # Initialize with the median of well-separated two-center hypotheses.
    ids = np.flatnonzero(angular)
    i, j = np.random.default_rng(42).choice(ids, size=(2, 1024))
    dx, dy = x[i]-x[j], y[i]-y[j]
    base = np.linalg.norm(dy, axis=1)
    use = base > np.median(base)*.5
    if use.sum() < 100:
        return None
    scale = np.median(np.sum(dx[use]*(dy[use] @ rot.T), axis=1)/base[use]**2)
    spread = np.median(np.linalg.norm(dx, axis=1))
    if scale <= 0 or spread <= 0:
        return None
    shift = np.median(x-scale*(y @ rot.T), axis=0)
    for threshold in (.35, .22, .15):
        err = np.linalg.norm(x-(scale*(y @ rot.T)+shift), axis=1)
        good = angular & (err < spread*threshold)
        if good.sum() < max(12, .6*len(x)):
            return None
        rot = rotation_mean(q[good])
        cx, cy = x[good].mean(0), y[good].mean(0)
        u, v = x[good]-cx, y[good]-cy
        if (v*v).sum() <= 0:
            return None
        scale = (u*(v @ rot.T)).sum() / (v*v).sum()
        if scale <= 0:
            return None
        shift = cx-scale*(rot @ cy)
    rms = np.sqrt(np.mean(np.sum((u-scale*(v @ rot.T))**2, axis=1)))
    return Sim3(scale, rot, shift), cy, spread, int(good.sum()), float(rms/spread)


def optimize(count, edges, seams=()):
    """Fix map zero and minimize relative log-scale, orientation and overlap-center errors."""
    maps = {0: Sim3(1., np.eye(3), np.zeros(3))}
    for _ in range(count):
        for i, j, transform, *_ in edges:
            if i in maps and j not in maps:
                maps[j] = maps[i].compose(transform)
            elif j in maps and i not in maps:
                maps[i] = maps[j].compose(transform.inverse())
    if len(maps) != count:
        raise ValueError(f"Disconnected submaps: {sorted(set(range(count))-maps.keys())}")
    # A short seam can constrain position and attitude only after independent
    # Sim(3) edges have established the scale of every map.
    full = len(edges)
    edges = [*edges, *seams]
    if len(edges) == count-1:
        return maps

    def update(m, delta):
        return Sim3(m.scale*math.exp(delta[0]), cv2.Rodrigues(delta[1:4])[0] @ m.rotation,
                    m.shift+delta[4:])

    def residual(a, b, t, center, spread, seam):
        pred = a.compose(t)
        r = b.rotation @ pred.rotation.T
        return np.r_[0. if seam else math.log(b.scale/pred.scale),
                     5*np.array([r[2, 1]-r[1, 2], r[0, 2]-r[2, 0], r[1, 0]-r[0, 1]]),
                     (b.apply(center)-pred.apply(center))/(a.scale*spread)]

    for _ in range(12):
        jac = np.zeros((7*len(edges), 7*(count-1)))
        errors = np.empty(len(jac))
        for k, (i, j, t, center, spread, support, rms) in enumerate(edges):
            a, b = maps[i], maps[j]
            args = t, center, spread, k >= full
            err = residual(a, b, *args)
            # A small subset of consistent frames is less reliable when
            # the rest of the overlap has drifted.
            weight = 12 if k >= full else max(12, support*min(1., support/100))
            w = math.sqrt(weight) / (.025+rms)
            row = slice(7*k, 7*(k+1))
            errors[row] = w*err
            for n in (i, j):
                if not n:
                    continue
                for h, delta in enumerate(np.eye(7)*1.e-6):
                    pair = (update(a, delta), b) if n == i else (a, update(b, delta))
                    jac[row, 7*(n-1)+h] = w*(residual(*pair, *args)-err)*1.e6
        step = np.linalg.lstsq(jac, -errors, rcond=None)[0]
        if np.linalg.norm(step) < 1.e-7:
            break
        for n, delta in enumerate(step.reshape(-1, 7), 1):
            maps[n] = update(maps[n], delta)
    return maps
