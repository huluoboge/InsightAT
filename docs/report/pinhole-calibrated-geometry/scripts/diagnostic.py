#!/usr/bin/env python3
"""Compare fixed-point and Newton inversion on a regular image grid."""
import json, math
from pathlib import Path
import numpy as np

B = Path('/home/recon/Git/04jones/insightat-branches/feature-fisheye')
W = B/'pinhole-calibrated-20261227'
P = B/'pinhole-eval-20261227'

def distort(x, y, c):
    r2 = x*x + y*y
    k1, k2, k3 = c.get('k1', 0), c.get('k2', 0), c.get('k3', 0)
    p1, p2 = c.get('p1', 0), c.get('p2', 0)
    rad = 1 + k1*r2 + k2*r2**2 + k3*r2**3
    return np.array([rad*x + 2*p2*x*y + p1*(r2 + 2*x*x),
                     rad*y + 2*p1*x*y + p2*(r2 + 2*y*y)])

def jac(x, y, c):
    r2 = x*x + y*y
    k1, k2, k3 = c.get('k1', 0), c.get('k2', 0), c.get('k3', 0)
    p1, p2 = c.get('p1', 0), c.get('p2', 0)
    rad = 1 + k1*r2 + k2*r2**2 + k3*r2**3
    dr = 2*(k1 + 2*k2*r2 + 3*k3*r2**2)
    return np.array([
        [rad + x*x*dr + 2*p2*y + 6*p1*x, x*y*dr + 2*p2*x + 2*p1*y],
        [x*y*dr + 2*p1*x + 2*p2*y, rad + y*y*dr + 2*p1*x + 6*p2*y]])

def solve(u, v, c):
    target = np.array([(u-c['cx'])/c['fx'], (v-c['cy'])/c['fy']])
    f = np.array([c['fx'], c['fy']])
    x = target.copy()
    fixed = False
    for _ in range(20):
        delta = distort(*x, c) - target
        x = x - delta
        if np.hypot(*delta) <= 1e-12:
            fixed = True
            break
    x = target.copy()
    newton = False
    for _ in range(50):
        e = (distort(*x, c)-target)*f
        if np.linalg.norm(e) <= 1e-9:
            newton = True
            break
        j = jac(*x, c)*f[:, None]
        try:
            step = np.linalg.solve(j, e)
        except np.linalg.LinAlgError:
            break
        scale = 1.
        accepted = False
        for _ in range(10):
            candidate = x-scale*step
            if np.linalg.norm((distort(*candidate, c)-target)*f) < np.linalg.norm(e):
                x = candidate
                accepted = True
                break
            scale *= .5
        if not accepted:
            break
    return fixed, newton

def main():
    result = {}
    for name in ['euroc-v1-01', 'euroc-v1-03', 'eth3d-office']:
        c = json.loads((P/name/'dataset.json').read_text())['cameras'][0]
        counts = dict(total=0, fixed_point_converged=0, newton_converged=0)
        for v in np.linspace(0, c['height']-1, 25):
            for u in np.linspace(0, c['width']-1, 35):
                a, b = solve(u, v, c)
                counts['total'] += 1
                counts['fixed_point_converged'] += int(a)
                counts['newton_converged'] += int(b)
        result[name] = counts
    (W/'diagnostic.json').write_text(json.dumps(result, indent=2)+'\n')
    print(json.dumps(result, indent=2))

if __name__ == '__main__':
    main()
