#!/usr/bin/env python3
"""Independent PnP on saved maps; motion capture is used only for evaluation."""
import re
from collections import Counter, defaultdict
import cv2
import numpy as np
from analyze import *


def correspondences(w, i, track_path, registered):
    _, a, ts = tracks(track_path)
    tri = {}
    for t, obs in enumerate(ts):
        if a['track_flags'][t] & 4:
            for o in obs:
                if o[0] in registered:
                    tri[o] = t
    votes = defaultdict(Counter)
    for (x, y), m in w.matches().items():
        if i not in (x, y):
            continue
        other = y if x == i else x
        if other not in registered:
            continue
        mask = w.geometry().get((x, y), {}).get('E_inliers', np.zeros(len(m['indices'])))
        for (f, g), ok in zip(m['indices'].astype(int), mask):
            if not ok:
                continue
            mine, theirs = (int(f), int(g)) if x == i else (int(g), int(f))
            if (other, theirs) in tri:
                votes[mine][tri[(other, theirs)]] += 1
    best = {}
    for f, v in votes.items():
        t, n = min(v.items(), key=lambda z: (-z[1], z[0]))
        if t not in best or n > best[t][1]:
            best[t] = (f, n)
    fs = [v[0] for v in best.values()]
    tids = list(best)
    X = np.array([a['track_xyz'][t] for t in tids], float).reshape(-1, 3)
    uv = w.feature(i)['keypoints'][fs, :2].astype(float).reshape(-1, 2)
    return fs, X, uv


def solve(w, i, X, uv):
    c = w.cams[i]
    if len(X) < 4:
        return None
    b, valid = ev.unproject(uv, c)
    # Use a virtual pinhole only for rays in front of the camera.
    front = valid & (b[:, 2] > 1e-6)
    ids = np.flatnonzero(front)
    if len(ids) < 4:
        return None
    norm = b[ids, :2] / b[ids, 2:3]
    cv2.setRNGSeed(1)
    threshold = 4.0 / c['fx']
    try:
        ok, rv, tv, inl = cv2.solvePnPRansac(
            X[ids], norm, np.eye(3), None, iterationsCount=2000,
            reprojectionError=threshold, confidence=.999, flags=cv2.SOLVEPNP_EPNP)
    except cv2.error:
        return None
    if not ok or inl is None or len(inl) < 4:
        return None
    sel = ids[inl.ravel()]
    rv, tv = cv2.solvePnPRefineLM(X[sel], norm[inl.ravel()], np.eye(3), None, rv, tv)
    R = cv2.Rodrigues(rv)[0]
    C = -R.T @ tv.ravel()
    return dict(R=R, C=C)


def evaluate_pose(w, i, pose, X, uv, alignment):
    c = w.cams[i]
    Xc = (X - pose['C']) @ pose['R'].T
    b, valid = ev.unproject(uv, c)
    e = np.linalg.norm(project(Xc, c) - uv, axis=1)
    good = valid & np.isfinite(e) & (np.einsum('ij,ij->i', Xc, b) > 0)
    if c['camera_model'] == 'brown':
        good &= Xc[:, 2] > 0
    in4 = good & (e <= 4)
    cells = set()
    for x, y in uv[in4]:
        cells.add((min(7, int(x / c['width'] * 8)), min(7, int(y / c['height'] * 8))))
    s = alignment['sim3']
    A = np.array(s['R'])
    C = s['scale'] * A @ pose['C'] + np.array(s['t'])
    g = GT[w.names[i]]
    # Rotation alignment from the registered cameras.
    return dict(
        inliers_4px=int(in4.sum()), inliers_12px=int(np.sum(good & (e <= 12))),
        cells_8x8=len(cells),
        position_mm=float(np.linalg.norm(C - np.array(g['C'])) * 1000),
        rotation_deg=angle(np.array(g['R']) @ A @ pose['R'].T))


def main():
    out = {}
    targets = {
        'historical-fixed': F / 'runs/tumvi-mixed/fixed--calibrated/work',
        'historical-before': F / 'runs/tumvi-mixed/before--calibrated/work',
    }
    for name, path in targets.items():
        w = Work(path)
        out[name] = {}
        for stage in ['checkpoint', 'final']:
            if stage == 'checkpoint':
                poses = w.poses(True)
                tp = w.path / 'incremental_sfm/final_refinement/checkpoint/tracks.isat_tracks'
            else:
                poses = w.poses()
                tp = w.path / 'incremental_sfm/tracks.isat_tracks'
            registered = {w.ids[n] for n in poses}
            al = ev.align(poses, GT)
            rows = []
            for i in sorted(w.names, key=lambda x: w.time[x]):
                if i in registered:
                    continue
                fs, X, uv = correspondences(w, i, tp, registered)
                row = dict(index=i, time=w.time[i], kind=w.kind[i], correspondences=len(fs))
                p = solve(w, i, X, uv)
                if p is not None:
                    row['independent_pnp'] = evaluate_pose(w, i, p, X, uv, al)
                # Reference pose transformed into reconstruction coordinates, evaluation only.
                s = al['sim3']
                A = np.array(s['R'])
                g = GT[w.names[i]]
                ref = dict(C=A.T @ (np.array(g['C']) - np.array(s['t'])) / s['scale'],
                           R=np.array(g['R']) @ A)
                row['reference_pose'] = evaluate_pose(w, i, ref, X, uv, al)
                rows.append(row)
            out[name][stage] = rows

    w = Work(targets['historical-fixed'])
    # Inspect the strongest bridge between registered image 2 and unregistered image 27.
    m = w.matches()[(2, 27)]
    idx = m['indices'].astype(int)
    mask = np.asarray(w.geometry()[(2, 27)]['E_inliers'], bool)
    _, _, initial = tracks(w.path / 'tracks/tracks.isat_tracks')
    lookup = {o: t for t in initial for o in t}
    bridge = {}
    for stage, tp in [
        ('checkpoint', w.path / 'incremental_sfm/final_refinement/checkpoint/tracks.isat_tracks'),
        ('final', w.path / 'incremental_sfm/tracks.isat_tracks')]:
        _, a, ts = tracks(tp)
        tri = {o for t, obs in enumerate(ts) if a['track_flags'][t] & 4 for o in obs}
        bridge[stage] = int(sum((2, int(f)) in tri for f, _ in idx[mask]))
    composition = Counter()
    poses = w.poses()
    reg = {w.ids[n] for n in poses}
    for f, g in idx[mask]:
        t = lookup.get((2, int(f)), [])
        nr = sum(i in reg for i, _ in t)
        composition[f'{nr} registered observations'] += 1
    bridge.update(matches=len(idx), inliers=int(mask.sum()),
                  initial_track_composition=dict(composition))
    out['bridge_2_27'] = bridge

    log = E / 'incremental/historical-fixed/log.txt'
    attempts = defaultdict(list)
    iteration = 0
    for line in log.read_text(errors='replace').splitlines():
        it = re.search(r'SfM iter #(\d+): registered=(\d+)', line)
        if it:
            iteration = int(it.group(1))
        r = re.search(r'resection image (\d+): (FAILED|TRIAL-OK).*?3D-2D=(\d+), inliers=(\d+)', line)
        if r:
            i = int(r.group(1))
            attempts[i].append(dict(iteration=iteration, status=r.group(2),
                                    correspondences=int(r.group(3)), inliers=int(r.group(4))))
    out['logged_attempts'] = {
        w.label(i): dict(index=i, attempts=len(v),
                         max_inliers=max(x['inliers'] for x in v),
                         last=v[-1])
        for i, v in sorted(attempts.items(), key=lambda z: w.time[z[0]])}

    # Registration order from pose snapshots.
    order = []
    seen = set()
    snap = E / 'incremental/historical-fixed/poses.jsonl'
    if snap.exists():
        for line in snap.read_text().splitlines():
            j = json.loads(line)
            if not order and not seen:
                out['snapshot_example_keys'] = list(j.keys())
            break
    save(E / 'analysis/pnp.json', out)
    for name in targets:
        print('===', name)
        for stage, rows in out[name].items():
            print('--', stage)
            for r in rows:
                print(json.dumps(r))
    print('bridge', bridge)
    print('attempts')
    for k, v in out['logged_attempts'].items():
        print(k, v)


if __name__ == '__main__':
    main()
