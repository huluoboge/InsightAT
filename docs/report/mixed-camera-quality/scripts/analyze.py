#!/usr/bin/env python3
"""Post-hoc analysis. Ground truth is used only to evaluate saved reconstructions."""
import csv, sys
from collections import Counter, defaultdict
import cv2
import numpy as np
from common import *

GT = load(P / 'data/tumvi-mixed/evaluation/ground_truth.json')


def skew(t):
    return np.array([[0, -t[2], t[1]], [t[2], 0, -t[0]], [-t[1], t[0], 0.]])


def essential(p1, p2):
    R = p2['R'] @ p1['R'].T
    t = p2['R'] @ (p1['C'] - p2['C'])
    n = np.linalg.norm(t)
    if n < 1e-12:
        return None
    return skew(t / n) @ R


def sampson(Em, uv1, uv2, c1, c2):
    b1, v1 = ev.unproject(uv1, c1)
    b2, v2 = ev.unproject(uv2, c2)
    r = np.einsum('ij,jk,ik->i', b2, Em, b1)
    den = np.zeros(len(r))
    h = .25
    for side in range(2):
        for axis in range(2):
            a1, a2 = uv1.copy(), uv2.copy()
            d1, d2 = uv1.copy(), uv2.copy()
            (a1 if side == 0 else a2)[:, axis] += h
            (d1 if side == 0 else d2)[:, axis] -= h
            x1 = ev.unproject(a1, c1)[0]
            x2 = ev.unproject(a2, c2)[0]
            y1 = ev.unproject(d1, c1)[0]
            y2 = ev.unproject(d2, c2)[0]
            g = (np.einsum('ij,jk,ik->i', x2, Em, x1) -
                 np.einsum('ij,jk,ik->i', y2, Em, y1)) / (2 * h)
            den += g * g
    with np.errstate(all='ignore'):
        e = np.abs(r) / np.sqrt(den)
    e[~(v1 & v2)] = np.inf
    e[~np.isfinite(e)] = np.inf
    return e


def angle(A):
    return float(np.degrees(np.arccos(np.clip((np.trace(A) - 1) / 2, -1, 1))))


def pose_arrays(d):
    return {n: dict(C=np.array(p['C'], float), R=np.array(p['R'], float).reshape(3, 3))
            for n, p in d.items()}


def colmap_points(path):
    """Return feature-coordinate lookup from exported COLMAP observations."""
    base = Path(path)
    images = ev.read_images(base / 'images.bin')
    ids, xyz, _ = ev.read_points(base / 'points3D.bin')
    return images, {int(i): x for i, x in zip(ids, xyz)}


def final_observations(w, sfm=None):
    sfm = Path(sfm) if sfm else w.path / 'incremental_sfm'
    images, points = colmap_points(sfm / 'colmap/sparse/0')
    out = {}
    unmatched = 0
    for im in images.values():
        i = w.ids[Path(im['name']).name]
        kp = w.feature(i)['keypoints'][:, :2]
        lookup = defaultdict(list)
        for f, (x, y) in enumerate(kp):
            lookup[(round(float(x), 3), round(float(y), 3))].append(f)
        for o in im['pts']:
            if int(o['id']) < 0 or int(o['id']) not in points:
                continue
            fs = lookup.get((round(float(o['x']), 3), round(float(o['y']), 3)), [])
            if not fs:
                d = np.linalg.norm(kp - [o['x'], o['y']], axis=1)
                f = int(np.argmin(d))
                if d[f] > .01:
                    unmatched += 1
                    continue
                fs = [f]
            for f in fs:
                out[(i, f)] = int(o['id'])
    return out, points, unmatched


def components(nodes, edges):
    parent = {n: n for n in nodes}
    def find(x):
        while parent[x] != x:
            parent[x] = parent[parent[x]]
            x = parent[x]
        return x
    for a, b in edges:
        parent[find(a)] = find(b)
    groups = defaultdict(list)
    for n in nodes:
        groups[find(n)].append(n)
    return sorted(groups.values(), key=lambda x: (-len(x), min(x)))


def analyze(name, path):
    w = Work(path)
    matches, geo = w.matches(), w.geometry()
    poses = w.poses()
    registered = {i for i, n in w.names.items() if n in poses}
    _, _, initial = tracks(w.path / 'tracks/tracks.isat_tracks')
    fm, fa, final = tracks(w.path / 'incremental_sfm/tracks.isat_tracks')
    track_of = {}
    conflicts = 0
    for t, obs in enumerate(initial):
        if len({i for i, _ in obs}) != len(obs):
            conflicts += 1
        for o in obs:
            track_of[o] = t
    final_obs, final_points, unmatched = final_observations(w)
    triangulated = {o: (t, fa['track_xyz'][t].astype(float))
                    for t, obs in enumerate(final) if fa['track_flags'][t] & 4 for o in obs}

    pairs = []
    residuals = defaultdict(lambda: defaultdict(list))
    gt_poses = pose_arrays(GT)
    per = {i: Counter() for i in w.names}
    for (i, j), m in matches.items():
        k = w.pair_kind(i, j)
        idx = m['indices'].astype(int)
        n = len(idx)
        g = geo.get((i, j), {})
        mask = np.asarray(g.get('E_inliers', np.zeros(n)), bool)
        uv1 = w.feature(i)['keypoints'][idx[:, 0], :2].astype(float)
        uv2 = w.feature(j)['keypoints'][idx[:, 1], :2].astype(float)
        coord_diff = max(float(np.max(np.abs(m['coords_pixel'][:, :2] - uv1), initial=0)),
                         float(np.max(np.abs(m['coords_pixel'][:, 2:] - uv2), initial=0)))
        Em = essential(gt_poses[w.names[i]], gt_poses[w.names[j]])
        ge = sampson(Em, uv1, uv2, w.cams[i], w.cams[j]) if Em is not None else np.full(n, np.inf)
        if 'E_matrix' in g:
            ee = sampson(np.asarray(g['E_matrix'], float).reshape(3, 3), uv1, uv2,
                         w.cams[i], w.cams[j])
        else:
            ee = np.full(n, np.inf)
        residuals[k]['gt_inliers'].extend(ge[mask].tolist())
        residuals[k]['gt_outliers'].extend(ge[~mask].tolist())
        residuals[k]['estimated_inliers'].extend(ee[mask].tolist())
        same = sum(track_of.get((i, int(a)), -1) == track_of.get((j, int(b)), -2)
                   for a, b in idx[mask])
        same_final = sum(final_obs.get((i, int(a)), -1) == final_obs.get((j, int(b)), -2)
                         for a, b in idx[mask])
        meta = g.get('meta_json', {})
        tv = meta.get('twoview', {})
        rot_err = None
        if 'R_matrix' in g:
            Rm = np.asarray(g['R_matrix'], float).reshape(3, 3)
            a, b = gt_poses[w.names[i]], gt_poses[w.names[j]]
            rot_err = angle(Rm @ (b['R'] @ a['R'].T).T)
        row = dict(i=i, j=j, time_i=w.time[i], time_j=w.time[j], kind=k,
                   registered_i=i in registered, registered_j=j in registered,
                   matches=n, inliers=int(mask.sum()),
                   gt_matches_4px=int(np.sum(ge <= 4)), gt_matches_16px=int(np.sum(ge <= 16)),
                   gt_inliers_4px=int(np.sum(ge[mask] <= 4)),
                   gt_inliers_16px=int(np.sum(ge[mask] <= 16)),
                   same_initial_track=int(same), same_final_point=int(same_final),
                   twoview=bool(tv), stable=bool(tv.get('stable', False)),
                   rotation_error_deg=rot_err, coordinate_difference=coord_diff,
                   geometry_type=meta.get('geometry', {}).get('E', {}).get('geometry_type'),
                   fundamental=bool(meta.get('geometry', {}).get('F', {}).get('estimated', False)))
        pairs.append(row)
        for a, b in [(i, j), (j, i)]:
            c = per[a]
            side = 'registered' if b in registered else 'unregistered'
            c[f'matches_to_{side}'] += n
            c[f'inliers_to_{side}'] += int(mask.sum())
            c[f'pairs_to_{side}'] += int(mask.sum() >= 10)
            c[f'inliers_to_{w.kind[b]}'] += int(mask.sum())

    kinds = {}
    for k in ['FF', 'FP', 'PP']:
        rows = [r for r in pairs if r['kind'] == k]
        possible = sum(w.pair_kind(i, j) == k for i in w.names for j in w.names if i < j)
        if not possible:
            continue
        s = {f: int(sum(r[f] for r in rows)) for f in [
            'matches', 'inliers', 'gt_matches_4px', 'gt_matches_16px', 'gt_inliers_4px',
            'gt_inliers_16px', 'same_initial_track', 'same_final_point', 'twoview', 'stable']}
        s.update(possible_pairs=possible, pairs=len(rows),
                 mean_inliers=float(np.mean([r['inliers'] for r in rows])) if rows else 0,
                 max_coordinate_difference=max([r['coordinate_difference'] for r in rows], default=0),
                 rotation_error_deg=ev.stats([r['rotation_error_deg'] for r in rows
                                              if r['rotation_error_deg'] is not None]))
        for f, vals in residuals[k].items():
            a = np.asarray(vals)
            s[f] = ev.stats(a[np.isfinite(a)])
            s[f + '_nonfinite'] = int(np.sum(~np.isfinite(a)))
        kinds[k] = s

    images = []
    for i in sorted(w.names, key=lambda x: w.time[x]):
        n = w.names[i]
        init_tracks = [t for t, obs in enumerate(initial) if any(a == i for a, _ in obs)]
        supported = sum(any(a != i and a in registered for a, _ in initial[t]) for t in init_tracks)
        direct = {}
        direct_conflicts = 0
        for (a, b), m in matches.items():
            if i not in (a, b):
                continue
            other = b if a == i else a
            if other not in registered:
                continue
            mask = np.asarray(geo.get((a, b), {}).get('E_inliers', np.zeros(len(m['indices']))), bool)
            for (fa_, fb), ok in zip(m['indices'].astype(int), mask):
                if not ok:
                    continue
                mine, theirs = (fa_, fb) if a == i else (fb, fa_)
                if (other, theirs) in triangulated:
                    t, X = triangulated[(other, theirs)]
                    direct.setdefault(mine, Counter())[t] += 1
        # Independent evaluation of available direct correspondences.
        corr = []
        for f, votes in direct.items():
            t = votes.most_common(1)[0][0]
            corr.append((f, t))
        row = dict(index=i, time=w.time[i], name=n, kind=w.kind[i], registered=i in registered,
                   features=int(len(w.feature(i)['keypoints'])),
                   initial_tracks=len(init_tracks), initial_tracks_to_registered=int(supported),
                   final_observations=sum(a == i for a, _ in final_obs),
                   direct_3d=len(corr), **dict(per[i]))
        images.append(row)

    def track_summary(ts, flags=None):
        lengths = [len(t) for t in ts]
        comp = Counter()
        for t in ts:
            ks = {w.kind[i] for i, _ in t}
            comp[''.join(sorted(ks))] += 1
        return dict(tracks=len(ts), observations=sum(lengths),
                    mean_length=float(np.mean(lengths)) if lengths else 0,
                    two_view=sum(l == 2 for l in lengths),
                    three_or_more=sum(l >= 3 for l in lengths),
                    composition=dict(comp))

    edges = [(r['i'], r['j']) for r in pairs if r['inliers'] >= 10]
    graph = {}
    for threshold in [10, 30, 50, 80, 100]:
        es = [(r['i'], r['j']) for r in pairs if r['inliers'] >= threshold]
        graph[str(threshold)] = [[w.label(i) for i in sorted(c, key=lambda x: w.time[x])]
                                 for c in components(list(w.names), es)]
    cross = [r for r in pairs if (r['i'] in registered) != (r['j'] in registered)]
    unreg = [i for i in w.names if i not in registered]
    return dict(
        name=name, path=str(w.path), registered=len(registered), kinds=kinds,
        initial_tracks=dict(track_summary(initial), conflicts=conflicts),
        final_tracks=track_summary([t for t, f in zip(final, fa['track_flags']) if f & 4]),
        final_export_unmatched=unmatched,
        graph_components=graph,
        unregistered_components=[[w.label(i) for i in sorted(c, key=lambda x: w.time[x])]
                                 for c in components(unreg, [(a, b) for a, b in edges
                                                             if a in unreg and b in unreg])],
        bridge=dict(pairs=len(cross), inliers=sum(r['inliers'] for r in cross),
                    max_inliers=max([r['inliers'] for r in cross], default=0)),
        images=images, pairs=pairs)


def main():
    targets = {
        'historical-before': F / 'runs/tumvi-mixed/before--calibrated/work',
        'historical-fixed': F / 'runs/tumvi-mixed/fixed--calibrated/work',
        'historical-fixed-cpu': F / 'runs/tumvi-mixed/fixed--calibrated-cpu/work',
    }
    for p in sorted((E / 'runs').glob('*/run.json')):
        if (p.parent / 'work/incremental_sfm/colmap/sparse/0/points3D.bin').exists():
            targets[p.parent.name] = p.parent / 'work'
    if len(sys.argv) > 1:
        targets = {k: v for k, v in targets.items() if k in sys.argv[1:]}
    out = E / 'analysis'
    out.mkdir(exist_ok=True)
    for name, path in targets.items():
        try:
            r = analyze(name, path)
        except KeyError:
            # The pre-fix configuration stored the effective camera document differently.
            raise
        save(out / f'{name}.json', r)
        print(name, r['registered'], {k: (v['pairs'], v['matches'], v['inliers'])
                                     for k, v in r['kinds'].items()}, flush=True)


if __name__ == '__main__':
    main()
