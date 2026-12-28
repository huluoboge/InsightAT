#!/usr/bin/env python3
import csv
import struct
from experiment import *

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
sys.path.insert(0, str(B/'pinhole-eval-20261227'))
import numpy as np
import evaluate as ev

NAMES = {
 'euroc-v1-01': 'EuRoC V1_01',
 'euroc-v1-03': 'EuRoC V1_03',
 'tumvi-room1': 'TUM-VI room1（默认视场）',
 'tumvi-room1-wide': 'TUM-VI room1（110°）',
 'tumvi-room4-wide': 'TUM-VI room4（110°）',
 'tumvi-room1-rear': 'TUM-VI room1（重新提取，110°）',
}
LABELS = {'cpu': 'CPU', 'cuda': '原 CUDA', 'bearing-cuda': '新 CUDA',
          'default-cpu': '默认 CPU'}
BROWN_PROJECT = ev.project

def read_idc(path):
    data = Path(path).read_bytes()
    if data[:4] != b'ISAT':
        raise ValueError(f'Invalid IDC: {path}')
    n = struct.unpack('<Q', data[8:16])[0]
    header = json.loads(data[16:16+n])
    start = 16+n
    start += (8-start % 8) % 8
    types = dict(float32='<f4', float64='<f8', uint8='u1', char='u1',
                 uint16='<u2', int32='<i4', int64='<i8')
    blobs = {}
    for b in header.get('blobs', []):
        a = start+b['offset']
        blobs[b['name']] = np.frombuffer(data[a:a+b['size']], dtype=types[b['dtype']])
    return header, blobs

def read_geo(directory):
    pairs = {}
    for p in sorted(Path(directory).glob('*.isat_geopack')):
        _, blobs = read_idc(p)
        for key, value in blobs.items():
            _, ids, field = key.split('/')
            a, b = map(int, ids.split('_'))
            pairs.setdefault((a, b), {})[field] = value
    return pairs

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

def angle(a, b):
    return float(np.degrees(np.arccos(np.clip(np.dot(a, b)/(np.linalg.norm(a)*np.linalg.norm(b)),
                                              -1, 1))))

def decompose(E, b1, b2):
    U, _, Vt = np.linalg.svd(E)
    if np.linalg.det(U) < 0:
        U[:, 2] *= -1
    if np.linalg.det(Vt) < 0:
        Vt[2, :] *= -1
    Wm = np.array([[0., -1, 0], [1, 0, 0], [0, 0, 1]])
    best = None
    for R in [U@Wm@Vt, U@Wm.T@Vt]:
        v = b2@R
        d = np.sum(b1*v, axis=1)
        for sign in [1, -1]:
            t = sign*U[:, 2]
            center = -R.T@t
            a, b = b1@center, v@center
            det = 1-d*d
            with np.errstate(divide='ignore', invalid='ignore'):
                z1 = (a-d*b)/det
                z2 = (d*a-b)/det
            count = int(np.sum((z1 > 0) & (z2 > 0)))
            if best is None or count > best[0]:
                best = (count, R, t)
    return best[1], best[2]

CACHE = {}

def dataset(name):
    if name not in CACHE:
        d = W/name
        project = load(d/'input/images_all.json')
        c = project['cameras'][0]
        matches = {}
        for p in load(d/'input/match/pairs_matched.json')['pairs']:
            a, b = p['image1_index'], p['image2_index']
            _, blobs = read_idc(d/'input/match'/f'{a}_{b}.isat_match')
            xy = blobs.get('coords_pixel', np.array([], dtype=np.float32)).reshape(-1, 4)
            r1, v1 = unproject(xy[:, :2], c)
            r2, v2 = unproject(xy[:, 2:], c)
            matches[a, b] = (r1, r2, v1, v2)
        names = {im['image_index']: Path(im['path']).name for im in project['images']}
        CACHE.clear()
        CACHE[name] = dict(matches=matches, names=names,
                           gt=load(d/'evaluation/ground_truth.json'))
    return CACHE[name]

def geometry_metrics(name, out, threshold):
    ds = dataset(name)
    geo = read_geo(out/'geo')
    result = dict(relative_rotation_deg=None, relative_translation_deg=None,
                  relative_pairs=0, rear_inlier_matches=0, rear_both_inlier_matches=0,
                  e_pairs_stored=0, e_pairs_with_f=0)
    relative = {}
    for key, g in geo.items():
        meta = json.loads(bytes(g['meta_json']).decode())
        if not meta['geometry']['E']['estimated'] or 'E_matrix' not in g:
            continue
        result['e_pairs_stored'] += 1
        result['e_pairs_with_f'] += int('F_matrix' in g)
        r1, r2, v1, v2 = ds['matches'][key]
        mask = g['E_inliers'].astype(bool)
        rear = (r1[:, 2] < 0) | (r2[:, 2] < 0)
        result['rear_inlier_matches'] += int(np.sum(mask & rear))
        result['rear_both_inlier_matches'] += int(np.sum(mask & (r1[:, 2] < 0) & (r2[:, 2] < 0)))
        n1, n2 = ds['names'][key[0]], ds['names'][key[1]]
        if n1 not in ds['gt'] or n2 not in ds['gt']:
            continue
        E = g['E_matrix'].astype(float).reshape(3, 3)
        if not np.isfinite(E).all() or np.linalg.norm(E) == 0:
            continue
        idx = np.flatnonzero(mask & v1 & v2)
        if len(idx) == 0:
            idx = np.flatnonzero(v1 & v2)
        idx = idx[::max(1, len(idx)//40)]
        R, t = decompose(E, r1[idx], r2[idx])
        g1, g2 = ds['gt'][n1], ds['gt'][n2]
        R1, R2 = np.array(g1['R']), np.array(g2['R'])
        Rg = R2@R1.T
        tg = R2@(np.array(g1['C'])-np.array(g2['C']))
        rot = float(np.degrees(np.arccos(np.clip((np.trace(R@Rg.T)-1)/2, -1, 1))))
        trans = angle(t, tg) if np.linalg.norm(tg) > 1e-6 else None
        relative[f'{key[0]}_{key[1]}'] = [rot, trans]
    result['relative_pairs'] = len(relative)
    if relative:
        result['relative_rotation_deg'] = float(np.median([v[0] for v in relative.values()]))
        ts = [v[1] for v in relative.values() if v[1] is not None]
        result['relative_translation_deg'] = float(np.median(ts)) if ts else None
        result['relative_success_5deg'] = float(np.mean([
            v[0] <= 5 and v[1] is not None and v[1] <= 5 for v in relative.values()]))
    return result, relative

def median(values):
    values = [v for v in values if v is not None]
    return float(np.median(values)) if values else None

def collect():
    rows, details = [], {}
    ray_stats = {}
    for name in DATASETS:
        d = W/name
        ds = dataset(name)
        ms = ds['matches'].values()
        ray_stats[name] = dict(
            matches=sum(len(x[0]) for x in ms),
            valid_matches=sum(int(np.sum(x[2] & x[3])) for x in ms),
            valid_matches_with_rear_ray=sum(int(np.sum(
                x[2] & x[3] & ((x[0][:, 2] < 0) | (x[1][:, 2] < 0)))) for x in ms),
            valid_matches_both_rear=sum(int(np.sum(
                x[2] & x[3] & (x[0][:, 2] < 0) & (x[1][:, 2] < 0))) for x in ms))
        ev.project = fisheye_project if is_fisheye(name) else BROWN_PROJECT
        gt = ds['gt']
        for threshold in [16, 4]:
            group, poses, relatives = {}, {}, {}
            for method in methods(name):
                out = d/f'{method}-{threshold}'
                if not (out/'geo.json').exists():
                    continue
                g = event(out/'geo.log', 'geo.complete')
                t = event(out/'tracks.log', 'tracks.build')
                adj = load(out/'geo/adjacency.json')['pairs'] if (out/'geo/adjacency.json').exists() else []
                pairs = load(out/'geo/pairs.json')['pairs'] if (out/'geo/pairs.json').exists() else []
                initial = ev.evaluate_run(d, out, gt)
                final = ev.evaluate_run(d, out/'final', gt) if (out/'final/sfm.json').exists() else {}
                gm, relative = geometry_metrics(name, out, threshold)
                row = dict(dataset=name, threshold_px=threshold, method=method,
                           input_pairs=len(ds['matches']),
                           pairs_E=g.get('pairs_with_E', g.get('pairs_E')),
                           pairs_F=g.get('pairs_with_F', g.get('pairs_F')),
                           admitted_pairs=len(pairs),
                           pairs_twoview=g.get('pairs_twoview_ok', g.get('pairs_twoview')),
                           recovered_pairs=g.get('pairs_recovered', g.get('pairs_recovered_from_F')),
                           e_inliers=sum(p['E_inliers'] for p in adj),
                           tracks=t.get('num_tracks'), observations=t.get('num_observations'),
                           cache_hits=g.get('ray_cache_hits'), cache_misses=g.get('ray_cache_misses'),
                           **gm)
                for stage, folder in [('geo', out), ('tracks', out), ('sfm', out),
                                      ('final', out/'final')]:
                    fn = folder/('sfm.json' if stage == 'final' else stage+'.json')
                    rec = load(fn) if fn.exists() else {}
                    row[stage+'_s'] = rec.get('wall_s')
                    row[stage+'_exit'] = rec.get('exit_code')
                    row[stage+'_peak_mib'] = rec.get('peak_rss_mib')
                    row[stage+'_gpu_mib'] = rec.get('peak_gpu_mib')
                row['total_s'] = sum(row[s+'_s'] or 0 for s in ['geo', 'tracks', 'sfm', 'final'])
                row['peak_mib'] = max((row[s+'_peak_mib'] or 0) for s in ['geo', 'tracks', 'sfm', 'final'])
                row['peak_gpu_mib'] = max((row[s+'_gpu_mib'] or 0) for s in ['geo', 'tracks', 'sfm', 'final'])
                if threshold == 16:
                    reps = []
                    for rep in range(1, 4):
                        p = W/'repeats'/name/f'{method}-{rep}'/'geo.json'
                        if p.exists():
                            reps.append(load(p))
                    row['geo_repeat_median_s'] = median([r['wall_s'] for r in reps])
                    row['geo_repeat_min_s'] = min((r['wall_s'] for r in reps), default=None)
                    row['geo_repeat_max_s'] = max((r['wall_s'] for r in reps), default=None)
                    row['geo_repeat_median_mib'] = median([r.get('peak_rss_mib') for r in reps])
                    row['geo_repeat_median_gpu_mib'] = median([r.get('peak_gpu_mib') for r in reps])
                for stage, r in [('initial', initial), ('final', final)]:
                    a = r.get('accuracy') or {}
                    row[stage+'_registered'] = r.get('registered', 0)
                    for metric in ['position_mm', 'rotation_deg']:
                        for stat in ['median', 'rmse']:
                            row[f'{stage}_{metric}_{stat}'] = (a.get(metric) or {}).get(stat)
                    row[stage+'_intrinsics_unchanged'] = (r.get('intrinsics') or {}).get('unchanged')
                    st = r.get('structure') or {}
                    row[stage+'_points'] = st.get('points')
                    row[stage+'_reprojection_median_px'] = (st.get('reprojection_px') or {}).get('median')
                if (out/'final/sfm/poses.json').exists():
                    poses[method] = ev.read_poses(out/'final/sfm', d)[1]
                group[method] = row
                relatives[method] = relative
                details[f'{name}/{method}-{threshold}'] = dict(initial=initial, final=final,
                                                               relative=relative)
            main = [m for m in ['cpu', 'cuda', 'bearing-cuda'] if m in poses]
            if main:
                common = set(gt)
                for m in main:
                    common &= set(poses[m])
                for m in group:
                    a = ev.align(poses[m], gt, common) if m in poses else None
                    group[m]['common_count'] = len(common) if a else None
                    group[m]['common_final_position_mm_rmse'] = a['position_mm']['rmse'] if a else None
            main = [m for m in ['cpu', 'cuda', 'bearing-cuda'] if m in relatives]
            if main:
                common = set(relatives[main[0]])
                for m in main:
                    common &= set(relatives[m])
                for m in group:
                    available = common & set(relatives[m])
                    group[m]['common_relative_pairs'] = len(available)
                    group[m]['common_relative_rotation_deg'] = median(
                        [relatives[m][k][0] for k in available])
                    group[m]['common_relative_translation_deg'] = median(
                        [relatives[m][k][1] for k in available])
            rows.extend(group.values())
    ev.project = BROWN_PROJECT
    save(W/'summary.json', rows)
    save(W/'ray-statistics.json', ray_stats)
    import gzip
    with gzip.open(W/'evaluation-details.json.gz', 'wt') as f:
        json.dump(details, f, ensure_ascii=False)
    if rows:
        keys = []
        for r in rows:
            for k in r:
                if k not in keys:
                    keys.append(k)
        with open(W/'summary.csv', 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=keys)
            w.writeheader()
            w.writerows(rows)
    return rows

def fmt(v, digits=2):
    if v is None:
        return '—'
    if isinstance(v, float):
        return f'{v:.{digits}f}'
    return str(v)

def tables(rows):
    specs = {
      'accuracy': [('final_registered', '注册数'), ('final_position_mm_rmse', '位置 RMSE (mm)'),
                   ('final_position_mm_median', '位置中位数 (mm)'),
                   ('final_rotation_deg_median', '旋转中位数 (°)'),
                   ('common_final_position_mm_rmse', '共同影像位置 RMSE (mm)')],
      'geometry': [('pairs_E', '有效 E 影像对'), ('admitted_pairs', '录取影像对'),
                   ('e_inliers', 'E 内点'), ('tracks', '轨迹'),
                   ('common_relative_rotation_deg', '共同影像对相对旋转 (°)'),
                   ('common_relative_translation_deg', '共同影像对相对平移 (°)'),
                   ('rear_inlier_matches', '含超过 90° 视线的内点')],
      'resources': [('geo_s', '几何 (s)'), ('tracks_s', '建轨 (s)'), ('sfm_s', '增量重建 (s)'),
                    ('final_s', '最终优化 (s)'), ('total_s', '合计 (s)'),
                    ('geo_peak_mib', '几何内存 (MiB)'), ('geo_gpu_mib', '几何显存 (MiB)'),
                    ('peak_mib', '全流程峰值内存 (MiB)')],
      'repeats': [('geo_repeat_median_s', '几何耗时中位数 (s)'),
                  ('geo_repeat_min_s', '最短 (s)'), ('geo_repeat_max_s', '最长 (s)'),
                  ('geo_repeat_median_mib', '内存中位数 (MiB)'),
                  ('geo_repeat_median_gpu_mib', '显存中位数 (MiB)')],
    }
    result = {}
    for key, cols in specs.items():
        lines = ['| 数据集 | 阈值 (px) | 方法 | ' + ' | '.join(c[1] for c in cols) + ' |',
                 '|---|---:|---|' + '---:|'*len(cols)]
        for r in rows:
            if key == 'repeats' and r['threshold_px'] != 16:
                continue
            lines.append('| ' + ' | '.join([NAMES[r['dataset']], str(r['threshold_px']),
                         LABELS[r['method']]] + [fmt(r.get(c[0])) for c in cols]) + ' |')
        result[key] = '\n'.join(lines)
    return result

if __name__ == '__main__':
    rows = collect()
    text = '\n\n'.join(tables(rows).values())+'\n'
    (W/'tables.md').write_text(text)
    print(text)
