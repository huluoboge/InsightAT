#!/usr/bin/env python3
"""Export per-image pose errors for every saved reconstruction.

Usage:
  python3 export_per_frame.py [extracted_archive_directory]

The extracted directory must contain the archives in this folder. Only saved
poses and reference data are read; no reconstruction is run.
"""
import csv, gzip, io, json, os, re, sys
from pathlib import Path
import numpy as np, yaml
from scipy.spatial.transform import Rotation, Slerp

HERE = Path(__file__).resolve().parent
GROUPS = ['dual-track-out-20261226', 'room2-prebuilt-diag-20261227',
          'room2-error-cause-20261227', 'room2-ba-replay-20261227',
          'fisheye-final-refinement-20261227', 'fisheye-generalization-20261227']

def load_csv(path):
    ts, rows = [], []
    with open(path) as f:
        for line in f:
            if line.strip() and not line.startswith('#'):
                p = line.strip().split(',')
                ts.append(int(p[0]))
                rows.append([float(x) for x in p[1:]])
    return np.array(ts, np.int64), np.array(rows)

def reference(root, k):
    if k in (1, 2):
        images = root / f'reference/room{k}/images_all.json'
        mocap = root / f'reference/room{k}/mav0/mocap0/data.csv'
        calib = root / f'reference/room{k}/dso/camchain.yaml'
    else:
        r = root / f'fisheye-generalization-20261227/room{k}'
        images, mocap, calib = r / 'input/images_all.json', r / 'mocap.csv', r / 'camchain.yaml'
    ims = json.loads(images.read_text())['images']
    ts = np.zeros(len(ims), np.int64)
    for j, im in enumerate(ims):
        ts[im.get('image_index', j)] = int(Path(im['path']).stem)
    mt, m = load_csv(mocap)
    T = np.array(yaml.safe_load(calib.read_text())['cam0']['T_cam_imu'])
    t0 = int(ts.min())
    inside = (ts >= mt[0]) & (ts <= mt[-1])
    idx = np.searchsorted(mt, ts, side='right') - 1
    ic = np.clip(idx, 0, len(mt) - 2)
    bracket = (mt[ic + 1] - mt[ic]) / 1e9
    exact = mt[np.clip(idx, 0, len(mt) - 1)] == ts
    keep = inside & ~((bracket > .020) & ~exact)
    t = (ts - t0) / 1e9
    world = Slerp((mt - t0) / 1e9, Rotation.from_quat(m[:, [4, 5, 6, 3]]))(t[inside])
    pos = np.stack([np.interp(t[inside], (mt - t0) / 1e9, m[:, c]) for c in range(3)], 1)
    ref = np.full((len(ts), 3), np.nan)
    gt = np.full((len(ts), 3, 3), np.nan)
    ref[inside] = pos + world.apply(-T[:3, :3].T @ T[:3, 3])
    gt[inside] = world.as_matrix() @ T[:3, :3].T
    return dict(t=t, ref=ref, gt=gt, keep=keep, inside=inside, ts=ts)

def align(d, poses):
    n = len(d['t'])
    reg = np.zeros(n, bool)
    C = np.full((n, 3), np.nan)
    R = np.full((n, 3, 3), np.nan)
    for q in poses:
        i = q['image_index']
        reg[i] = True
        C[i] = q['C']
        R[i] = np.array(q['R'], float).reshape(3, 3)
    m = reg & d['keep']
    err = np.full(n, np.nan)
    rot = np.full(n, np.nan)
    aligned = np.full((n, 3), np.nan)
    if m.sum() < 3:
        return reg, m, err, rot, aligned
    x, y = C[m], d['ref'][m]
    u, s, vt = np.linalg.svd((x - x.mean(0)).T @ (y - y.mean(0)))
    sign = np.array([1., 1., np.linalg.det(u @ vt)])
    scale = (s * sign).sum() / ((x - x.mean(0)) ** 2).sum()
    A = (u * sign) @ vt
    tr = y.mean(0) - scale * x.mean(0) @ A
    aligned[reg] = scale * C[reg] @ A + tr
    err[m] = np.linalg.norm(aligned[m] - y, axis=1) * 1000
    ac = np.einsum('ij,njk->nik', A.T, R[m].transpose(0, 2, 1))
    rel = np.einsum('nji,njk->nik', d['gt'][m], ac)
    rot[m] = np.degrees(Rotation.from_matrix(rel).magnitude())
    return reg, m, err, rot, aligned

def room_of(rel):
    p = Path(rel)
    if p.parts[0] == 'fisheye-generalization-20261227':
        return int(p.parts[1][4:])
    if 'room1' in str(p):
        return 1
    return 2

def fmt(v):
    return '' if not np.isfinite(v) else f'{v:.6f}'

def main():
    root = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(
        '/home/recon/Git/04jones/insightat-branches/feature-fisheye')
    refs = {k: reference(root, k) for k in (1, 2, 4, 6)}
    summary = []
    for g in GROUPS:
        files = []
        for d, ds, fs in os.walk(root / g):
            ds[:] = [x for x in ds if x not in {'feat', 'feat_retrieval', 'match', 'geo',
                     'retrieval_match_work', 'images', '__pycache__', 'colmap', 'bundler'}]
            if Path(d).name == 'sfm' and 'poses.json' in fs:
                files.append(Path(d) / 'poses.json')
        with (HERE / f'per-frame-{g}.csv.gz').open('wb') as raw:
            with gzip.GzipFile(filename='', mode='wb', fileobj=raw, mtime=0) as gz:
                with io.TextIOWrapper(gz, encoding='utf-8', newline='') as f:
                    w = csv.writer(f, lineterminator='\n')
                    w.writerow(['run', 'room', 'image_index', 'time_s', 'status',
                                'position_error_mm', 'rotation_error_deg',
                                'aligned_x_m', 'aligned_y_m', 'aligned_z_m',
                                'mocap_x_m', 'mocap_y_m', 'mocap_z_m'])
                    for p in sorted(files):
                        run = str(p.parent.parent.relative_to(root))
                        k = room_of(run)
                        d = refs[k]
                        poses = json.loads(p.read_text())['poses']
                        reg, m, err, rot, al = align(d, poses)
                        for i in range(len(reg)):
                            if not reg[i]:
                                status = 'unregistered'
                            elif m[i]:
                                status = 'evaluated'
                            elif not d['inside'][i]:
                                status = 'outside_mocap'
                            else:
                                status = 'mocap_gap'
                            w.writerow([run, k, i, f"{d['t'][i]:.3f}", status,
                                        fmt(err[i]), fmt(rot[i]),
                                        *[fmt(v) for v in al[i]], *[fmt(v) for v in d['ref'][i]]])
                        e = err[m]
                        row = dict(run=run, room=k, registered=int(reg.sum()), evaluated=int(m.sum()))
                        if len(e):
                            row.update(median_mm=round(float(np.median(e)), 3),
                                       rmse_mm=round(float(np.sqrt(np.mean(e ** 2))), 3),
                                       p95_mm=round(float(np.percentile(e, 95)), 3),
                                       max_mm=round(float(e.max()), 3),
                                       gt50=int((e > 50).sum()),
                                       rotation_median_deg=round(float(np.median(rot[m])), 3))
                        ev = p.parent.parent / 'evaluation.json'
                        if ev.exists() and len(e):
                            old = json.loads(ev.read_text()).get('pose', {}).get('position_mm', {})
                            if 'rmse' in old:
                                row['original_rmse_mm'] = old['rmse']
                                row['matches_original'] = abs(old['rmse'] - row['rmse_mm']) <= .002
                        summary.append(row)
        print(g, len(files), flush=True)
    keys = ['run', 'room', 'registered', 'evaluated', 'median_mm', 'rmse_mm', 'p95_mm',
            'max_mm', 'gt50', 'rotation_median_deg', 'original_rmse_mm', 'matches_original']
    with (HERE / 'per-frame-summary.csv').open('w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=keys, lineterminator='\n')
        w.writeheader()
        w.writerows(summary)
    print('mismatches:', [r for r in summary if r.get('matches_original') is False])

if __name__ == '__main__':
    main()
