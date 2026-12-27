#!/usr/bin/env python3
import csv
from experiment import *
import evaluate as ev

LABELS = {'old-cpu': '现有 CPU', 'old-cuda': '现有 CUDA',
          'new-cpu': '新 CPU', 'new-cuda': '新 CUDA'}

def collect():
    rows = []
    details = {}
    for name in ['euroc-v1-01', 'euroc-v1-03', 'eth3d-office']:
        d = P/name
        gt = load(d/'evaluation/ground_truth.json')
        for threshold in ([16] if name == 'eth3d-office' else [16, 8, 4]):
            group = {}
            poses = {}
            for method in METHODS:
                out = W/name/f'{method}-{threshold}'
                if not (out/'geo.json').exists():
                    continue
                g = event(out/'geo.log', 'geo.complete')
                t = event(out/'tracks.log', 'tracks.build')
                adj = load(out/'geo/adjacency.json')['pairs'] if (out/'geo/adjacency.json').exists() else []
                pairs = load(out/'geo/pairs.json')['pairs'] if (out/'geo/pairs.json').exists() else []
                initial = ev.evaluate_run(d, out, gt)
                final = ev.evaluate_run(d, out/'final', gt) if (out/'final/sfm.json').exists() else {}
                row = dict(dataset=name, threshold_px=threshold, method=method,
                           input_pairs=len(load(d/'input/match/pairs_matched.json')['pairs']),
                           pairs_E=g.get('pairs_with_E', g.get('pairs_E')),
                           pairs_F=g.get('pairs_with_F', g.get('pairs_F')),
                           admitted_pairs=len(pairs),
                           pairs_twoview=g.get('pairs_twoview_ok', g.get('pairs_twoview')),
                           recovered_pairs=g.get('pairs_recovered_from_F'),
                           e_inliers=sum(p['E_inliers'] for p in adj),
                           f_inliers=sum(p['F_inliers'] for p in adj),
                           tracks=t.get('num_tracks'), observations=t.get('num_observations'),
                           cache_hits=g.get('ray_cache_hits'), cache_misses=g.get('ray_cache_misses'),
                           cache_invalidations=g.get('ray_cache_invalidations'))
                if row['cache_hits'] is not None:
                    total = row['cache_hits'] + row['cache_misses']
                    row['cache_hit_rate'] = row['cache_hits']/total if total else None
                else:
                    row['cache_hit_rate'] = None
                memories = []
                for stage, folder, filename in [
                    ('geo', out, 'geo.json'), ('tracks', out, 'tracks.json'),
                    ('sfm', out, 'sfm.json'), ('final', out/'final', 'sfm.json')]:
                    rec = load(folder/filename) if (folder/filename).exists() else {}
                    row[stage+'_s'] = rec.get('wall_s')
                    row[stage+'_exit'] = rec.get('exit_code')
                    row[stage+'_peak_mib'] = rec.get('peak_rss_mib')
                    if rec.get('peak_rss_mib') is not None:
                        memories.append(rec['peak_rss_mib'])
                row['total_s'] = sum(row[s+'_s'] or 0 for s in ['geo', 'tracks', 'sfm', 'final'])
                row['peak_mib'] = max(memories) if memories else None
                for stage, r in [('initial', initial), ('final', final)]:
                    a = r.get('accuracy') or {}
                    row[stage+'_registered'] = r.get('registered', 0)
                    for metric, prefix in [('position_mm', 'position_mm'), ('rotation_deg', 'rotation_deg')]:
                        for stat in ['median', 'rmse']:
                            row[f'{stage}_{prefix}_{stat}'] = (a.get(metric) or {}).get(stat)
                    row[stage+'_intrinsics_unchanged'] = (r.get('intrinsics') or {}).get('unchanged')
                    st = r.get('structure') or {}
                    row[stage+'_points'] = st.get('points')
                    row[stage+'_reprojection_median_px'] = (st.get('reprojection_px') or {}).get('median')
                final_dir = out/'final/sfm'
                if (final_dir/'poses.json').exists():
                    poses[method] = ev.read_poses(final_dir, d)[1]
                group[method] = row
                details[f'{name}/{method}-{threshold}'] = dict(initial=initial, final=final)
            if poses:
                common = set(gt)
                for p in poses.values():
                    common &= set(p)
                for method, row in group.items():
                    a = ev.align(poses[method], gt, common) if method in poses else None
                    row['common_count'] = len(common) if a else None
                    row['common_final_position_mm_rmse'] = a['position_mm']['rmse'] if a else None
                    row['common_final_rotation_deg_median'] = a['rotation_deg']['median'] if a else None
            rows.extend(group.values())
    save(W/'summary.json', rows)
    save(W/'evaluation-details.json', details)
    if rows:
        keys = list(rows[0])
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
    names = {'euroc-v1-01': 'EuRoC V1_01', 'euroc-v1-03': 'EuRoC V1_03',
             'eth3d-office': 'ETH3D office'}
    lines = {}
    a = ['| 数据集 | 阈值 (px) | 方法 | 增量注册数 | 最终注册数 | 增量位置 RMSE (mm) | 最终位置 RMSE (mm) | 最终位置中位数 (mm) | 最终旋转中位数 (°) | 共同影像最终 RMSE (mm) |',
         '|---|---:|---|---:|---:|---:|---:|---:|---:|---:|']
    b = ['| 数据集 | 阈值 (px) | 方法 | 有效 E 影像对 | 录取影像对 | E 内点 | 轨迹 | 观测 | F 恢复影像对 |',
         '|---|---:|---|---:|---:|---:|---:|---:|---:|']
    c = ['| 数据集 | 阈值 (px) | 方法 | 几何 (s) | 建轨 (s) | 增量重建 (s) | 最终优化 (s) | 合计 (s) | 峰值内存 (MiB) |',
         '|---|---:|---|---:|---:|---:|---:|---:|---:|']
    for r in rows:
        head = [names[r['dataset']], str(r['threshold_px']), LABELS[r['method']]]
        a.append('| ' + ' | '.join(head + [fmt(r.get(k)) for k in [
            'initial_registered', 'final_registered', 'initial_position_mm_rmse',
            'final_position_mm_rmse', 'final_position_mm_median', 'final_rotation_deg_median',
            'common_final_position_mm_rmse']]) + ' |')
        b.append('| ' + ' | '.join(head + [fmt(r.get(k)) for k in [
            'pairs_E', 'admitted_pairs', 'e_inliers', 'tracks', 'observations',
            'recovered_pairs']]) + ' |')
        c.append('| ' + ' | '.join(head + [fmt(r.get(k)) for k in [
            'geo_s', 'tracks_s', 'sfm_s', 'final_s', 'total_s', 'peak_mib']]) + ' |')
    return dict(accuracy='\n'.join(a), geometry='\n'.join(b), resources='\n'.join(c))

if __name__ == '__main__':
    rows = collect()
    ts = tables(rows)
    text = '\n\n'.join(ts.values()) + '\n'
    (W/'tables.md').write_text(text)
    print(text)
