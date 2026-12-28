#!/usr/bin/env python3
"""Evaluate archived pipeline results. Reference poses are used only after reconstruction."""
import argparse, csv, json, struct
from pathlib import Path
import numpy as np

def load(p):
    return json.loads(Path(p).read_text())

def save(p, x):
    Path(p).write_text(json.dumps(x, indent=2, ensure_ascii=False) + '\n')

def stats(x):
    x = np.asarray(x, dtype=float)
    if len(x) == 0:
        return None
    return dict(mean=float(np.mean(x)), median=float(np.median(x)),
                rmse=float(np.sqrt(np.mean(x*x))), p95=float(np.percentile(x, 95)),
                max=float(np.max(x)))

def project(X, c):
    with np.errstate(divide='ignore', invalid='ignore'):
        u = X[:, 0] / X[:, 2]
        v = X[:, 1] / X[:, 2]
    r2 = u*u + v*v
    rad = 1 + c['k1']*r2 + c['k2']*r2**2 + c.get('k3', 0)*r2**3
    p1, p2 = c.get('p1', 0), c.get('p2', 0)
    ud = rad*u + 2*p2*u*v + p1*(r2 + 2*u*u)
    vd = rad*v + 2*p1*u*v + p2*(r2 + 2*v*v)
    return np.stack([c['fx']*ud + c['cx'], c['fy']*vd + c['cy']], axis=1)

def read_images(path):
    imgs = {}
    with open(path, 'rb') as f:
        n = struct.unpack('<Q', f.read(8))[0]
        for _ in range(n):
            data = struct.unpack('<idddddddi', f.read(64))
            name = bytearray()
            while True:
                c = f.read(1)
                if c == b'\0':
                    break
                name += c
            n2 = struct.unpack('<Q', f.read(8))[0]
            dt = np.dtype([('x', '<f8'), ('y', '<f8'), ('id', '<i8')])
            pts = np.frombuffer(f.read(24*n2), dtype=dt).copy()
            imgs[int(data[0])] = dict(name=name.decode(), pts=pts)
    return imgs

def read_points(path):
    with open(path, 'rb') as f:
        n = struct.unpack('<Q', f.read(8))[0]
        ids, xyz, errors = [], [], []
        for _ in range(n):
            a = struct.unpack('<QdddBBBd', f.read(43))
            ln = struct.unpack('<Q', f.read(8))[0]
            f.seek(8*ln, 1)
            ids.append(a[0]); xyz.append(a[1:4]); errors.append(a[7])
    return np.array(ids, dtype=np.int64), np.array(xyz, dtype=float).reshape(-1, 3), np.array(errors)

def align(poses, gt, subset=None):
    names = sorted(set(poses) & set(gt))
    if subset is not None:
        names = sorted(set(names) & set(subset))
    if len(names) < 3:
        return None
    X = np.array([poses[n]['C'] for n in names])
    Y = np.array([gt[n]['C'] for n in names])
    mx, my = X.mean(0), Y.mean(0)
    xc, yc = X-mx, Y-my
    U, S, Vt = np.linalg.svd(yc.T @ xc / len(names))
    D = np.eye(3)
    if np.linalg.det(U) * np.linalg.det(Vt) < 0:
        D[-1, -1] = -1
    R = U @ D @ Vt
    var = np.mean(np.sum(xc*xc, axis=1))
    s = float(np.sum(S*np.diag(D)) / var) if var > 0 else 0.
    t = my - s*R@mx
    aligned = s*X@R.T + t
    pos = np.linalg.norm(aligned-Y, axis=1)*1000

    # Rotation alignment uses camera orientations only.
    M = np.zeros((3, 3))
    for n in names:
        M += np.array(gt[n]['R']).T @ poses[n]['R']
    U2, _, Vt2 = np.linalg.svd(M)
    D2 = np.eye(3)
    if np.linalg.det(U2 @ Vt2) < 0:
        D2[-1, -1] = -1
    Rrot = U2 @ D2 @ Vt2

    def angle(A):
        c = (np.trace(A)-1)/2
        return float(np.degrees(np.arccos(np.clip(c, -1, 1))))

    rot, rot_sim = [], []
    for n in names:
        Rg = np.array(gt[n]['R'])
        Re = poses[n]['R']
        rot.append(angle(Rg @ Rrot @ Re.T))
        rot_sim.append(angle(Rg @ R @ Re.T))
    rot = np.array(rot)
    return dict(
        count=len(names), position_mm=stats(pos), rotation_deg=stats(rot),
        rotation_sim3_deg=stats(np.array(rot_sim)),
        position_gt_50mm=int(np.sum(pos > 50)), position_gt_100mm=int(np.sum(pos > 100)),
        rotation_gt_2deg=int(np.sum(rot > 2)),
        sim3=dict(scale=s, R=R.tolist(), t=t.tolist()),
        per_image={n: dict(position_mm=float(a), rotation_deg=float(b),
                           aligned_C=c.tolist())
                   for n, a, b, c in zip(names, pos, rot, aligned)})

def fisheye_project(X, c):
    rho = np.hypot(X[:, 0], X[:, 1])
    theta = np.arctan2(rho, X[:, 2])
    t2 = theta*theta
    td = theta*(1+c.get('k1', 0)*t2+c.get('k2', 0)*t2**2+
                c.get('k3', 0)*t2**3+c.get('k4', 0)*t2**4)
    scale = np.divide(td, rho, out=np.ones_like(td), where=rho > 1e-15)
    return np.stack([c['fx']*X[:, 0]*scale+c['cx'],
                     c['fy']*X[:, 1]*scale+c['cy']], axis=1)

def unproject(uv, c):
    uv = np.asarray(uv, dtype=float).reshape(-1, 2)
    x = (uv[:, 0]-c['cx'])/c['fx']
    y = (uv[:, 1]-c['cy'])/c['fy']
    if c['camera_model'] == 'opencv_fisheye':
        td = np.hypot(x, y)
        th = td.copy()
        for _ in range(20):
            t2 = th*th
            f = th*(1+c.get('k1', 0)*t2+c.get('k2', 0)*t2**2+
                    c.get('k3', 0)*t2**3+c.get('k4', 0)*t2**4)-td
            df = (1+3*c.get('k1', 0)*t2+5*c.get('k2', 0)*t2**2+
                  7*c.get('k3', 0)*t2**3+9*c.get('k4', 0)*t2**4)
            th -= f/df
        scale = np.divide(np.sin(th), td, out=np.ones_like(td), where=td > 1e-15)
        b = np.stack([x*scale, y*scale, np.cos(th)], axis=1)
        limit = c.get('theta_max') or (np.pi/2-1e-9)
        return b, th <= limit+1e-9
    u, v = x.copy(), y.copy()
    for _ in range(20):
        r2 = u*u+v*v
        k1, k2, k3 = c.get('k1', 0), c.get('k2', 0), c.get('k3', 0)
        p1, p2 = c.get('p1', 0), c.get('p2', 0)
        rad = 1+k1*r2+k2*r2**2+k3*r2**3
        dr = k1+2*k2*r2+3*k3*r2**2
        fx = rad*u+2*p2*u*v+p1*(r2+2*u*u)-x
        fy = rad*v+2*p1*u*v+p2*(r2+2*v*v)-y
        a = rad+2*u*u*dr+2*p2*v+6*p1*u
        b = 2*u*v*dr+2*p2*u+2*p1*v
        d = rad+2*v*v*dr+2*p1*u+6*p2*v
        det = a*d-b*b
        u -= (d*fx-b*fy)/det
        v -= (a*fy-b*fx)/det
    b = np.stack([u, v, np.ones_like(u)], axis=1)
    b /= np.linalg.norm(b, axis=1, keepdims=True)
    return b, np.isfinite(b).all(axis=1)

DATASETS = ['eth3d-office', 'euroc-v1-01', 'tumvi-room1', 'tumvi-room1-wide', 'tumvi-mixed']
ORDER = ['baseline', 'default', 'default-record', 'default-reregister', 'default-refine',
         'default-on', 'baseline-fisheye', 'legacy-fisheye', 'calibrated-off', 'calibrated',
         'calibrated-cpu', 'calibrated-legacy-cuda']

def compact(a):
    return None if a is None else {k: v for k, v in a.items() if k != 'per_image'}

def poses_from(p, names):
    out = {}
    for q in p['poses']:
        if q.get('registered', True):
            out[names[q['image_index']]] = dict(
                C=np.array(q['C'], float), R=np.array(q['R'], float).reshape(3, 3),
                camera_index=q.get('camera_index', 0))
    return out

def structure(sfm, p, poses):
    base = sfm/'colmap/sparse/0'
    if not (base/'points3D.bin').exists():
        return None
    images = read_images(base/'images.bin')
    ids, xyz, _ = read_points(base/'points3D.bin')
    order = np.argsort(ids)
    ids, xyz = ids[order], xyz[order]
    errors, per_camera = [], {}
    rear = behind = 0
    max_angle = 0.
    for im in images.values():
        n = Path(im['name']).name
        if n not in poses:
            continue
        obs = im['pts']
        obs = obs[obs['id'] >= 0]
        if not len(obs):
            continue
        idx = np.searchsorted(ids, obs['id'])
        valid = idx < len(ids)
        valid[valid] &= ids[idx[valid]] == obs['id'][valid]
        obs, idx = obs[valid], idx[valid]
        q = poses[n]
        ci = q['camera_index']
        c = p['cameras'][ci]
        X = (xyz[idx]-q['C']) @ q['R'].T
        if c.get('camera_model', 'brown') == 'opencv_fisheye':
            uv = fisheye_project(X, c)
            bearings, _ = unproject(np.stack([obs['x'], obs['y']], axis=1), c)
            angles = np.degrees(np.arccos(np.clip(bearings[:, 2], -1, 1)))
            rear += int(np.sum(angles > 90))
            if len(angles):
                max_angle = max(max_angle, float(angles.max()))
            behind += int(np.sum(np.einsum('ij,ij->i', X, bearings) <= 0))
        else:
            uv = project(X, c)
            behind += int(np.sum(X[:, 2] <= 0))
        e = np.linalg.norm(uv-np.stack([obs['x'], obs['y']], axis=1), axis=1)
        errors.append(e)
        per_camera.setdefault(str(ci), []).append(e)
    e = np.concatenate(errors) if errors else np.array([])
    pc = {}
    for ci, vals in per_camera.items():
        a = np.concatenate(vals)
        pc[ci] = dict(observations=int(len(a)), reprojection_px=stats(a[np.isfinite(a)]))
    return dict(points=int(len(ids)), observations=int(len(e)),
                fisheye_observations_over_90deg=rear,
                max_fisheye_incidence_deg=max_angle if max_angle else None,
                inconsistent_direction=behind,
                nonfinite_reprojections=int(np.sum(~np.isfinite(e))),
                reprojection_px=stats(e[np.isfinite(e)]), per_camera=pc)

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('root', nargs='?', default=str(Path(__file__).resolve().parent))
    args = ap.parse_args()
    root = Path(args.root)
    all_results = {}
    for ds in DATASETS:
        d = root/'data'/ds
        if not (root/'runs'/ds).exists():
            continue
        gt = load(d/'evaluation/ground_truth.json')
        runs, poses = {}, {}
        variants = sorted((root/'runs'/ds).iterdir(),
                          key=lambda p: ORDER.index(p.name) if p.name in ORDER else 100)
        for out in variants:
            for recfile in sorted(out.glob('*.json')):
                stage = recfile.stem
                snap = out/f'{stage}-snapshot'
                if not snap.is_dir():
                    continue
                rec = load(recfile)
                key = out.name if stage == 'run' else out.name+'/'+stage
                r = {k: rec.get(k) for k in ['exit_code', 'wall_s', 'peak_rss_mib', 'peak_gpu_mib',
                                             'user_s', 'system_s']}
                r['non_event_stdout_lines'] = len(rec.get('non_event_stdout_lines', []))
                if (snap/'result.json').exists():
                    result = load(snap/'result.json')
                    for k in ['status', 'strategy', 'geometry_backend', 'postprocessing', 'warnings']:
                        r[k] = result.get(k)
                    r['cameras'] = result.get('cameras')
                if (snap/'sfm_timing.json').exists():
                    r['timing'] = {s['step']: s['elapsed_s']
                                   for s in load(snap/'sfm_timing.json')['steps']}
                sfm = snap/'incremental_sfm'
                if (sfm/'poses.json').exists():
                    project = load(snap/'images_all.json')
                    names = {im['image_index']: Path(im['path']).name for im in project['images']}
                    p = load(sfm/'poses.json')
                    ps = poses_from(p, names)
                    poses[key] = ps
                    r['registered'] = len(ps)
                    r['input_images'] = len(project['images'])
                    r['accuracy'] = align(ps, gt)
                    r['structure'] = structure(sfm, p, ps)
                    counts = {}
                    for q in ps.values():
                        ci = str(q['camera_index'])
                        counts[ci] = counts.get(ci, 0)+1
                    r['registered_per_camera'] = counts
                    if r.get('strategy') == 'calibrated':
                        r['fixed_intrinsics_unchanged'] = all(
                            c.get('input') == c.get('final') for c in r.get('cameras', []))
                        # The main-run manifests omitted fisheye field-of-view metadata.
                        # Compare the projection parameters recorded by the final poses.
                        given = load(d/'cameras.json')['cameras']
                        same = len(given) == len(p['cameras'])
                        for g, c in zip(given, p['cameras']):
                            same &= g['camera_model'] == c.get('camera_model', 'brown')
                            same &= all(g[k] == c.get(k) for k in ['fx', 'fy', 'cx', 'cy',
                                                                  'width', 'height'])
                            dist = dict(g['distortion'])
                            if g['camera_model'] == 'brown':
                                dist['p1'], dist['p2'] = dist['p2'], dist['p1']
                            same &= all(v == c.get(k, 0) for k, v in dist.items())
                        r['projection_intrinsics_unchanged'] = bool(same)
                report = sfm/'final_refinement/report.json'
                if report.exists():
                    rep = load(report)
                    r['postprocessing_seconds'] = rep.get('total_seconds')
                    r['holdout_selection'] = rep.get('holdout_selection')
                    r['refinement_rounds'] = [
                        {k: x.get(k) for k in ['round', 'accepted', 'reason']}
                        for x in rep.get('high_precision_rounds', [])]
                    r['rejected_candidates'] = [
                        {k: x.get(k) for k in ['stage', 'reason', 'held_out', 'held_out_predictive',
                                              'common']}
                        for x in rep.get('rejected_candidates', [])]
                    r['acceptance_checks'] = [
                        {k: x.get(k) for k in ['stage', 'held_out', 'held_out_predictive', 'common',
                                              'original_hash_holdout_two_view',
                                              'original_hash_holdout_multiview']}
                        for x in rep.get('acceptance_checks', [])]
                cp = sfm/'final_refinement/checkpoint/checkpoint.json'
                if cp.exists() and key in poses:
                    c = load(cp)
                    before = {}
                    for i, q in enumerate(c['poses']):
                        if q.get('registered', True):
                            before[names[i]] = dict(C=np.array(q['C'], float),
                                                    R=np.array(q['R'], float).reshape(3, 3))
                    common = set(before) & set(poses[key]) & set(gt)
                    b = align(before, gt, common)
                    a = align(poses[key], gt, common)
                    r['checkpoint_comparison'] = dict(
                        before=compact(b), after=compact(a),
                        registered_before=len(before), registered_after=len(poses[key]),
                        worsened_over_10mm=sum(
                            a['per_image'][n]['position_mm'] - b['per_image'][n]['position_mm'] > 10
                            for n in common) if a and b else None)
                runs[key] = r

        comparisons = {}
        pairs = [('baseline', 'default'), ('default', 'default-record'),
                 ('default', 'default-reregister'), ('default', 'default-refine'),
                 ('default', 'default-on'), ('baseline-fisheye', 'legacy-fisheye'),
                 ('calibrated-off', 'calibrated'), ('calibrated', 'calibrated-cpu'),
                 ('calibrated', 'calibrated-legacy-cuda')]
        for key in poses:
            if '/' in key:
                base = key.split('/')[0]
                pairs.append((base, key))
        for a, b in pairs:
            if a not in poses or b not in poses:
                continue
            common = set(poses[a]) & set(poses[b]) & set(gt)
            same = set(poses[a]) == set(poses[b])
            diff = None
            if same and poses[a]:
                diff = max(float(max(np.max(np.abs(poses[a][n]['C']-poses[b][n]['C'])),
                                     np.max(np.abs(poses[a][n]['R']-poses[b][n]['R']))))
                           for n in poses[a])
            comparisons[a+' -> '+b] = dict(
                before=compact(align(poses[a], gt, common)),
                after=compact(align(poses[b], gt, common)),
                same_registered_images=same, max_absolute_pose_difference=diff,
                gained=sorted(set(poses[b])-set(poses[a])),
                lost=sorted(set(poses[a])-set(poses[b])))
        main_keys = [k for k in poses if '/' not in k]
        if main_keys:
            common = set(gt)
            for k in main_keys:
                common &= set(poses[k])
            for k in main_keys:
                runs[k]['common_accuracy'] = compact(align(poses[k], gt, common))
        all_results[ds] = dict(runs=runs, comparisons=comparisons)
    save(root/'summary.json', all_results)

    fields = ['dataset', 'run', 'exit_code', 'registered', 'points', 'observations',
              'position_rmse_mm', 'position_median_mm', 'rotation_median_deg',
              'reprojection_median_px', 'over_90deg', 'wall_s', 'peak_rss_mib', 'peak_gpu_mib',
              'reregistration', 'refinement']
    rows = []
    for ds, data in all_results.items():
        for key, r in data['runs'].items():
            a = r.get('accuracy') or {}
            s = r.get('structure') or {}
            post = r.get('postprocessing') or {}
            row = dict(dataset=ds, run=key, exit_code=r['exit_code'], registered=r.get('registered'),
                       points=s.get('points'), observations=s.get('observations'),
                       position_rmse_mm=(a.get('position_mm') or {}).get('rmse'),
                       position_median_mm=(a.get('position_mm') or {}).get('median'),
                       rotation_median_deg=(a.get('rotation_deg') or {}).get('median'),
                       reprojection_median_px=(s.get('reprojection_px') or {}).get('median'),
                       over_90deg=s.get('fisheye_observations_over_90deg'),
                       wall_s=r['wall_s'], peak_rss_mib=r['peak_rss_mib'],
                       peak_gpu_mib=r['peak_gpu_mib'],
                       reregistration=(post.get('reregistration') or {}).get('status'),
                       refinement=(post.get('refinement') or {}).get('status'))
            rows.append(row)
    with open(root/'summary.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        w.writerows(rows)
    for row in rows:
        print(' | '.join(f'{v:.3f}' if isinstance(v, float) else str(v) for v in row.values()))

if __name__ == '__main__':
    main()
