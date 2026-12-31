"""Fit an additive IMU timestamp correction using visual and integrated rotations."""
import cv2
import numpy as np


def estimate_offset(times, q, ts, samples):
    # Same support throughout the search. Interpolate integrated rotations
    # by short chords between adjacent high-rate samples.
    limit = 20000000
    ids = np.flatnonzero((times >= ts[0]+limit) & (times <= ts[-1]-limit))
    if len(ids) < 30:
        raise ValueError("too little shared time for offset estimation")
    a, b = ids[:-2], ids[2:]
    visual = q[a].transpose(0, 2, 1) @ q[b]
    dt = ((times[b]-times[a])*1e-9)[:, None]
    increments = .5*(samples[1:, :3]+samples[:-1, :3])*np.diff(ts)[:, None]*1e-9
    integrated = np.empty((len(ts), 3, 3))
    integrated[0] = np.eye(3)
    for i, w in enumerate(increments):
        integrated[i+1] = integrated[i] @ cv2.Rodrigues(w)[0]

    def cost(shift):
        t = times[ids]-shift
        k = np.clip(ts.searchsorted(t)-1, 0, len(ts)-2)
        alpha = ((t-ts[k])/(ts[k+1]-ts[k]))[:, None, None]
        r = integrated[k] + alpha*(integrated[k+1]-integrated[k])
        diff = visual.transpose(0, 2, 1) @ (r[:-2].transpose(0, 2, 1) @ r[2:])
        skew = diff-diff.transpose(0, 2, 1)
        omega = .5*skew[:, [2, 0, 1], [1, 2, 0]]/dt
        # Profile out constant gyro bias, cap influence of poor visual poses.
        residual = omega-np.median(omega, axis=0)
        return np.log1p((residual**2).sum(axis=1)/.025**2).mean()

    best = 0
    for step, width in ((2000000, 10), (200000, 10), (20000, 10)):
        best = min(range(max(-limit, best-width*step), min(limit, best+width*step)+1, step),
                   key=cost)
    if abs(best) >= limit-2000000:
        raise ValueError("clock estimate near search boundary")
    contrast = min(cost(best-2000000), cost(best+2000000))-cost(best)
    if contrast < .003:
        raise ValueError("insufficient rotation variation to estimate clock offset")
    return best


def clock_terms(times, ts, samples, bias, edges):
    """Right rotation tangent and linear increments per second added to IMU stamps."""
    origin = times[0]
    endpoints = np.column_stack([np.interp(times-origin, ts-origin, col) for col in samples.T])
    endpoints[:, :3] -= bias
    terms = []
    # A positive clock correction moves both integration limits earlier.
    # The shifted initial attitude also rotates the integration frame.
    for (r, v, p, *_), a, b, h in zip(edges, endpoints, endpoints[1:], np.diff(times)*1e-9):
        dr = r.T @ a[:3]-b[:3]
        dv = np.cross(a[:3], v)+a[3:]-r @ b[3:]
        dp = np.cross(a[:3], p)+h*a[3:]-v
        terms.append([dr.tolist(), dv.tolist(), dp.tolist()])
    return terms
