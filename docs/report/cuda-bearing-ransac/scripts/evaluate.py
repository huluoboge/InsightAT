#!/usr/bin/env python3
import sys, struct
from common import *
import numpy as np
from scipy.spatial.transform import Rotation

GROUPS = ['A', 'B', 'C', 'D', 'E', 'F', 'G', 'H']
MAIN = [n for n in DATASETS if n != 'tum-fr1-xyz']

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

def read_poses(sfm, d):
    p = load(sfm/'poses.json')
    images = load(d/'input/images_all.json')['images']
    names = {im['image_index']: Path(im['path']).name for im in images}
    poses = {}
    for q in p['poses']:
        if q.get('registered', True) is False:
            continue
        poses[names[q['image_index']]] = dict(
            C=np.array(q['C'], dtype=float), R=np.array(q['R'], dtype=float).reshape(3, 3),
            camera_index=q['camera_index'])
    return p, poses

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

def structure(sfm, p, poses, d):
    base = sfm/'colmap/sparse/0'
    if not (base/'points3D.bin').exists():
        return None
    ims = read_images(base/'images.bin')
    ids, xyz, _ = read_points(base/'points3D.bin')
    order = np.argsort(ids)
    ids, xyz = ids[order], xyz[order]
    errors = []
    behind = 0
    for im in ims.values():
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
        Xc = (xyz[idx]-q['C']) @ q['R'].T
        uv = project(Xc, p['cameras'][q['camera_index']])
        e = np.linalg.norm(uv-np.stack([obs['x'], obs['y']], axis=1), axis=1)
        errors.append(e)
        behind += int(np.sum(Xc[:, 2] <= 0))
    e = np.concatenate(errors) if errors else np.array([])
    finite = np.isfinite(e)
    return dict(points=int(len(ids)), observations=int(len(e)),
                behind_camera=behind, nonfinite_reprojections=int(np.sum(~finite)),
                reprojection_px=stats(e[finite]),
                finite_points=bool(np.isfinite(xyz).all()))

def intrinsic_check(p, d):
    src = load(d/'calibration.json')
    out = p['cameras']
    if len(src) != len(out):
        return dict(unchanged=False, max_abs_difference=None)
    diffs = []
    models = True
    for a, b in zip(src, out):
        models &= a['camera_model'] == b.get('camera_model', 'brown')
        for k in ['fx', 'fy', 'cx', 'cy', 'k1', 'k2', 'k3', 'k4', 'p1', 'p2']:
            diffs.append(abs(float(a[k])-float(b.get(k, 0))))
    return dict(unchanged=bool(models and max(diffs) <= 1e-10), max_abs_difference=max(diffs))

def evaluate_run(d, out, gt=None):
    gt = gt if gt is not None else load(d/'evaluation/ground_truth.json')
    out = Path(out)
    r = {}
    if (out/'sfm.json').exists():
        rec = load(out/'sfm.json')
        r['exit_code'] = rec['exit_code']
        r['process_time_s'] = rec['wall_s']
        r['process_peak_rss_mib'] = rec.get('peak_rss_mib')
    sfm = out/'sfm'
    if not (sfm/'poses.json').exists():
        r['registered'] = 0
        return r
    p, poses = read_poses(sfm, d)
    r['registered'] = len(poses)
    r['input_images'] = load(d/'dataset.json')['images']
    r['registration_ratio'] = len(poses)/r['input_images']
    r['intrinsics'] = intrinsic_check(p, d)
    r['finite_poses'] = bool(all(np.isfinite(q['C']).all() and np.isfinite(q['R']).all()
                                 for q in poses.values()))
    r['accuracy'] = align(poses, gt)
    r['structure'] = structure(sfm, p, poses, d)
    log = (out/'sfm.log').read_text(errors='replace') if (out/'sfm.log').exists() else ''
    import re
    logical = re.findall(r'logical tracks: checked=(\d+) split=(\d+) merged=(\d+)', log)
    r['logical_tracks'] = dict(checked=sum(int(a) for a, b, c in logical),
                               split=sum(int(b) for a, b, c in logical),
                               merged=sum(int(c) for a, b, c in logical))
    r['direct_match_enabled'] = 'uses verified direct matches' in log
    return r

def compact(a):
    if a is None:
        return None
    return {k: v for k, v in a.items() if k != 'per_image'}

def evaluate_dataset(name):
    d = W/name
    gt = load(d/'evaluation/ground_truth.json')
    result = dict(dataset=name, runs={})
    poses = {}
    for g in GROUPS + ['Bsave']:
        out = d/'runs'/g
        if not (out/'sfm.json').exists():
            continue
        if g == 'Bsave':
            result['checkpoint_run'] = load(out/'sfm.json')
            continue
        result['runs'][g] = evaluate_run(d, out, gt)
        if (out/'sfm/poses.json').exists():
            poses[g] = read_poses(out/'sfm', d)[1]

    cp = d/'runs/checkpoint/checkpoint.json'
    if cp.exists():
        c = load(cp)
        images = load(d/'input/images_all.json')['images']
        names = {im['image_index']: Path(im['path']).name for im in images}
        checkpoint_poses = {}
        for i, q in enumerate(c['poses']):
            if q['registered']:
                checkpoint_poses[names[i]] = dict(
                    C=np.array(q['C'], dtype=float), R=np.array(q['R'], dtype=float).reshape(3, 3))
        result['checkpoint_accuracy'] = align(checkpoint_poses, gt)
        result['checkpoint_registered'] = len(checkpoint_poses)
        result['checkpoint_comparisons'] = {}
        for g in ['C', 'D', 'E', 'F']:
            if g in poses:
                common = set(checkpoint_poses) & set(poses[g]) & set(gt)
                result['checkpoint_comparisons'][g] = dict(
                    before=compact(align(checkpoint_poses, gt, common)),
                    after=compact(align(poses[g], gt, common)))

    main = [g for g in ['A', 'B', 'C', 'D', 'E', 'F'] if g in poses]
    if main:
        common = set(gt)
        for g in main:
            common &= set(poses[g])
        result['common_main'] = sorted(common)
        for g in main:
            result['runs'][g]['common_accuracy'] = compact(align(poses[g], gt, common))
    for x, y in [('A', 'B'), ('B', 'C'), ('B', 'D'), ('B', 'E'), ('B', 'F'),
                 ('A', 'G'), ('H', 'B'), ('A', 'E')]:
        if x in poses and y in poses:
            common = set(poses[x]) & set(poses[y]) & set(gt)
            ax, ay = align(poses[x], gt, common), align(poses[y], gt, common)
            result.setdefault('pairwise', {})[x+'_'+y] = dict(
                before=compact(ax), after=compact(ay),
                gained=sorted(set(poses[y])-set(poses[x])),
                lost=sorted(set(poses[x])-set(poses[y])))

    def rec(path):
        p = d/path
        return load(p) if p.exists() else None

    timing = rec('input/match_timing.json')
    steps = {s['step']: s['elapsed_s'] for s in timing['steps']} if timing else {}
    shared = [rec('input/create.json'), rec('input/extract.json')]
    match = rec('input/match.json')
    geo_cuda_s = steps.get('geo', 0.)
    # The combined match process includes descriptor matching and CUDA geometry.
    shared_time = sum(r['wall_s'] for r in shared) + match['wall_s'] - geo_cuda_s
    shared_mem = max(r.get('peak_rss_mib', 0) for r in shared)
    result['preprocessing'] = dict(
        create_s=shared[0]['wall_s'], extract_s=shared[1]['wall_s'],
        combined_match_and_cuda_geo_s=match['wall_s'], internal_steps=steps,
        shared_s=shared_time, cuda_geo_s=geo_cuda_s,
        cpu_geo_s=rec('runs/cpu/geo.json')['wall_s'] if rec('runs/cpu/geo.json') else None)

    for g, r in result['runs'].items():
        tr = {'A': 'A', 'B': 'B', 'C': 'B', 'D': 'B', 'E': 'B', 'F': 'B',
              'G': 'G', 'H': 'H'}[g]
        use_cuda = g in ['A', 'G']
        t = rec(f'runs/{tr}-tracks/tracks.json')
        geo_s = geo_cuda_s if use_cuda else result['preprocessing']['cpu_geo_s']
        geo_mem = match.get('peak_rss_mib', 0) if use_cuda else rec('runs/cpu/geo.json').get('peak_rss_mib', 0)
        sfm_s = r['process_time_s']
        sfm_mem = r['process_peak_rss_mib'] or 0
        final_s = 0.
        if g in ['C', 'D', 'E', 'F']:
            b = result['runs']['B']
            final_s = sfm_s
            sfm_s = b['process_time_s'] + final_s
            sfm_mem = max(sfm_mem, b['process_peak_rss_mib'] or 0)
        r['resources'] = dict(
            shared_frontend_s=shared_time, geometry_s=geo_s, tracks_s=t['wall_s'],
            sfm_s=sfm_s, final_stage_s=final_s,
            reconstruction_s=geo_s+t['wall_s']+sfm_s,
            total_s=shared_time+geo_s+t['wall_s']+sfm_s,
            sfm_peak_rss_mib=sfm_mem,
            total_peak_rss_mib=max(shared_mem, geo_mem, t.get('peak_rss_mib', 0), sfm_mem))
    save(d/'evaluation/results.json', result)
    return result

if __name__ == '__main__':
    for n in sys.argv[1:] or MAIN:
        if not (W/n/'runs').exists():
            continue
        r = evaluate_dataset(n)
        print('===', n)
        for g, v in r['runs'].items():
            a = v.get('accuracy')
            if a:
                print(g, 'reg', v['registered'],
                      'pos med/rmse/p95 %.2f %.2f %.2f' % tuple(a['position_mm'][k] for k in ['median','rmse','p95']),
                      'rot %.3f' % a['rotation_deg']['median'],
                      'time %.2f final %.2f mem %.1f' % (
                          v['resources']['sfm_s'], v['resources']['final_stage_s'],
                          v['resources']['sfm_peak_rss_mib']),
                      'K', v['intrinsics']['unchanged'],
                      'struct', v['structure']['points'] if v['structure'] else None,
                      'reproj %.3f' % v['structure']['reprojection_px']['median'] if v['structure'] and v['structure']['reprojection_px'] else None)
            else:
                print(g, v)
