#!/usr/bin/env python3
"""Generate Markdown tables for the mixed-camera report."""
import csv
from collections import defaultdict
import numpy as np
from common import *

S = load(E / 'analysis/summary.json')['runs']
C = load(E / 'analysis/connectivity.json')
H = load(E / 'analysis/historical-fixed.json')

LABELS = {
    'historical-before': '历史混合，评审修复前',
    'historical-fixed': '历史混合，当前版本',
    'historical-fixed-cpu': '历史混合，当前版本，CPU 几何验证',
    'mixed': '混合，原相机分配',
    'fisheye': '纯鱼眼',
    'pinhole': '纯针孔',
    'mixed-swapped': '混合，交换两种相机',
    'mixed-chrono': '混合，按时间交替',
    'mixed-chrono-swapped': '混合，按时间交替并交换',
    'mixed-pinhole-10': '混合，10 张针孔',
    'mixed-pinhole-30': '混合，30 张针孔',
    'mixed-cpu': '混合，CPU 几何验证',
    'pinhole-cpu': '纯针孔，CPU 几何验证',
    'mixed-geo4': '混合，几何阈值 4 像素',
    'mixed-match8': '混合，放宽匹配输出数量',
    'mixed-wide-pinhole': '混合，宽视场针孔',
    'pinhole-wide': '纯针孔，宽视场',
    'ablation-historical-fixed': '复现历史混合运行',
    'ablation-balanced-init': '改用修复前的初始像对',
    'ablation-no-logical': '关闭逻辑轨迹',
    'ablation-full-ba': '平差使用全部轨迹，关闭网格子集',
    'ablation-weak-recovery': '弱影像恢复 weak',
    'ablation-colmap-recovery': '弱影像恢复 colmap',
    'ablation-threshold-25': '注册阈值 25',
    'ablation-threshold-20': '注册阈值 20',
    'ablation-threshold-12': '注册阈值 12',
    'ablation-threshold-6': '注册阈值 6',
    'ablation-full-ba-threshold-20': '完整平差，注册阈值 20',
    'ablation-late-init': '指定 24F–30P 初始化',
    'ablation-late-pinhole-init': '指定 25P–26P 初始化',
    'ablation-late-init-relaxed': '指定 24F–30P，部分放宽初始化',
    'ablation-late-pinhole-init-relaxed': '指定 25P–26P，部分放宽初始化',
    'ablation-late-init-low-angle': '指定 24F–30P，允许小三角化角',
    'ablation-late-pinhole-init-low-angle': '指定 25P–26P，允许小三角化角',
    'ablation-fisheye-init': '指定 0F–2F 初始化',
}


def f(x, n=3):
    return '—' if x is None else f'{x:.{n}f}'


def table(head, rows):
    out = ['| ' + ' | '.join(head) + ' |',
           '|' + '|'.join(['---'] + ['---:'] * (len(head) - 1)) + '|']
    out += ['| ' + ' | '.join(str(c) for c in r) + ' |' for r in rows]
    return '\n'.join(out)


def rm(a):
    return a['position_mm']['rmse'] if a else None


def run_table(names):
    rows = []
    for n in names:
        r = S[n]
        if 'registered' not in r:
            rows.append([f'{LABELS[n]} (`{n}`)', '初始化失败', '—', '—', '—', '—', '—', '—'])
            continue
        b = r['registered_by_camera']
        rows.append([
            f'{LABELS[n]} (`{n}`)', f"{r['registered']}/40",
            f"{b['F'][0]}/{b['F'][1]}", f"{b['P'][0]}/{b['P'][1]}",
            f(rm(r['before_accuracy'])), f(rm(r['accuracy'])),
            f(r['common30']['rmse_mm']) if r['common30']['complete'] else '—',
            ' '.join(r['unregistered']) or '无'])
    return table(['实验', '注册', '鱼眼', '针孔', '后处理前 RMSE (mm)', '最终 RMSE (mm)',
                  '共同 30 张 RMSE (mm)', '未注册影像'], rows)


def generate():
    t = {}
    t['main'] = run_table(['historical-before', 'historical-fixed', 'historical-fixed-cpu',
                           'mixed', 'fisheye', 'pinhole', 'mixed-swapped'])
    t['extra'] = run_table(['mixed-chrono', 'mixed-chrono-swapped', 'mixed-pinhole-10',
                            'mixed-pinhole-30', 'mixed-wide-pinhole', 'pinhole-wide'])
    t['front'] = run_table(['mixed', 'mixed-cpu', 'mixed-geo4', 'mixed-match8', 'pinhole-cpu'])
    t['ablation'] = run_table([n for n in LABELS if n.startswith('ablation-') and
                               'late-' not in n and 'fisheye-init' not in n])
    t['late'] = run_table([n for n in LABELS if 'late-' in n])
    # Late runs have many missing images; replace the last column with registered images.
    lines = t['late'].splitlines()
    lines[0] = lines[0].replace('未注册影像', '已注册影像')
    for k, n in enumerate([n for n in LABELS if 'late-' in n], start=2):
        r = S[n]
        if 'registered' in r:
            missing = set(r['unregistered'])
            w = Work(F / 'runs/tumvi-mixed/fixed--calibrated/work')
            reg = [w.label(i) for i in sorted(w.names, key=lambda x: w.time[x])
                   if w.label(i) not in missing]
            cells = lines[k].split('|')
            cells[-2] = ' ' + ' '.join(reg) + ' '
            lines[k] = '|'.join(cells)
    t['late'] = '\n'.join(lines)

    rows = []
    for n in ['mixed', 'fisheye', 'pinhole', 'mixed-swapped']:
        row = [LABELS[n]]
        for seed in [1, 2, 3]:
            r = S[n if seed == 1 else f'{n}-seed{seed}']
            row.append(f"{r['registered']}/40，{f(rm(r['accuracy']))} mm")
        rows.append(row)
    t['seeds'] = table(['实验', '种子 1', '种子 2', '种子 3'], rows)

    rows = []
    for n in ['historical-fixed', 'mixed', 'fisheye', 'pinhole', 'mixed-swapped', 'mixed-chrono',
              'mixed-chrono-swapped', 'mixed-pinhole-10', 'mixed-pinhole-30',
              'mixed-wide-pinhole', 'pinhole-wide', 'mixed-match8']:
        g = C[n]['groups']
        rows.append([LABELS[n]] + [
            f"{g.get(k, {}).get('verified_pairs', 0)} / {g.get(k, {}).get('inliers', 0)}"
            for k in ['within_registered', 'bridge', 'within_missing']])
    t['connectivity'] = table(['实验', '原 31 张已注册影像之间', '两组影像之间', '原 9 张未注册影像之间'], rows)

    rows = []
    names = {'FF': '鱼眼–鱼眼', 'FP': '鱼眼–针孔', 'PP': '针孔–针孔'}
    for k, v in H['kinds'].items():
        rows.append([names[k], f"{v['pairs']}/{v['possible_pairs']}", v['matches'], v['inliers'],
                     f"{100 * v['inliers'] / v['matches']:.1f}%", f(v['mean_inliers'], 1),
                     f"{100 * v['gt_inliers_4px'] / v['inliers']:.1f}%",
                     f"{v['same_initial_track']} ({100 * v['same_initial_track'] / v['inliers']:.1f}%)",
                     f"{v['same_final_point']} ({100 * v['same_final_point'] / v['inliers']:.1f}%)"])
    t['geometry'] = table(['影像对', '验证通过/全部', '匹配', '几何内点', '保留率', '平均内点',
                           '与动捕极线误差 ≤4 px', '进入同一初始轨迹', '进入同一最终三维点'], rows)

    rows = []
    for k in ['FF', 'FP', 'PP']:
        a = H['kinds'][k]
        c = load(E / 'analysis/historical-fixed-cpu.json')['kinds'][k]
        rows.append([names[k], a['inliers'], c['inliers'], a['twoview'],
                     f(a['rotation_error_deg']['median'], 2), c['twoview'],
                     f(c['rotation_error_deg']['median'], 2)])
    t['twoview'] = table(['影像对', 'CUDA 内点', 'CPU 内点', 'CUDA 两视位姿数',
                          'CUDA 旋转误差中位数 (°)', 'CPU 两视位姿数', 'CPU 旋转误差中位数 (°)'], rows)

    pnp = load(E / 'analysis/pnp.json')
    cp = {r['index']: r for r in pnp['historical-fixed']['checkpoint']}
    fi = {r['index']: r for r in pnp['historical-fixed']['final']}
    rows = []
    for r in H['images']:
        if r['registered']:
            continue
        i = r['index']
        a, b = cp[i], fi[i]
        p = b.get('independent_pnp')
        rows.append([f"{r['time']}{r['kind']}", i, r['features'],
                     r.get('inliers_to_registered', 0), r.get('inliers_to_unregistered', 0),
                     r['initial_tracks'], r['initial_tracks_to_registered'],
                     a['correspondences'], b['correspondences'],
                     f"{p['inliers_4px']} / {p['inliers_12px']}" if p else '—',
                     f(p['position_mm'], 2) if p else '—'])
    t['unregistered'] = table(
        ['时间序号', '内部索引', '特征', '连向已注册影像的内点', '连向未注册影像的内点', '初始轨迹',
         '含已注册影像的初始轨迹', '后处理前 2D–3D', '后处理后 2D–3D',
         '独立 PnP 内点 (4 px / 12 px)', '独立 PnP 位置误差 (mm)'], rows)

    per = defaultdict(dict)
    with open(E / 'analysis/per_image.csv') as fh:
        for r in csv.DictReader(fh):
            per[int(r['time'])][r['run']] = r
    motion = {m['time']: m for m in load(E / 'analysis/summary.json')['motion']}
    rows = []
    for im in H['images']:
        tt = im['time']
        m = motion.get(tt)
        row = [f"{tt}{im['kind']}", im['index'],
               f"{m['dt_s']:.1f}" if m else '—',
               f"{m['translation_m']:.2f}" if m else '—',
               f"{m['rotation_deg']:.1f}" if m else '—',
               im['features'], im['final_observations']]
        for n in ['historical-fixed', 'fisheye', 'pinhole', 'mixed-swapped']:
            r = per[tt][n]
            row.append(f"{float(r['position_mm']):.2f}" if r['registered'] == '1' else '未注册')
        rows.append(row)
    t['images'] = table(['时间序号', '内部索引', '与前一帧间隔 (s)', '位移 (m)', '转角 (°)',
                         '历史混合特征数', '历史混合最终观测', '历史混合误差 (mm)', '纯鱼眼误差 (mm)',
                         '纯针孔误差 (mm)', '交换相机误差 (mm)'], rows)

    rows = []
    for n in ['ablation-threshold-20', 'ablation-threshold-12', 'ablation-threshold-6']:
        r = S[n]
        rows.append([LABELS[n], f(r['reference31']['rmse_mm']),
                     '，'.join(f"{k} {v['position_mm']:.1f}" for k, v in
                              sorted(r['added_relative_to_historical'].items(),
                                     key=lambda z: int(z[0][:-1])))])
    t['added'] = table(['实验', '原 31 张影像 RMSE (mm)', '新增影像位置误差 (mm)'], rows)

    rows = []
    for n in ['historical-fixed', 'mixed']:
        for s in S[n].get('seed_evaluation', []):
            rows.append([LABELS[n], s['strategy']['name'], s['metrics']['registered_images'],
                         s['metrics']['triangulated_points'], f(s['metrics']['score'])])
    t['seed_eval'] = table(['运行', '初始策略', '试运行注册影像', '三维点', '得分'], rows)

    rows = []
    for n in ['historical-fixed', 'mixed', 'fisheye', 'pinhole', 'mixed-swapped']:
        r = S[n]
        s = r['structure']
        rows.append([LABELS[n], s['points'], s['observations'],
                     f(s['reprojection_px']['median']), f(r['accuracy']['rotation_deg']['median']),
                     '是' if r['final_intrinsics_match_input'] else '否',
                     s['inconsistent_direction'], s['nonfinite_reprojections']])
    t['structure'] = table(['实验', '三维点', '观测', '重投影中位数 (px)', '旋转中位数 (°)',
                            '内参与输入一致', '方向不一致观测', '非有限重投影'], rows)

    rows = []
    for n, r in S.items():
        if r['group'] == 'runs' and 'registered' in r:
            rows.append([f"`{n}`", f(r['wall_s'], 1), f(r['peak_rss_mib'], 1),
                         '是' if r['shared_features_verified'] else '否'])
    t['timing'] = table(['实验', '耗时 (s)', '峰值内存 (MiB)', '特征 SHA-256 一致'], rows)

    mp = E / 'analysis/matching.json'
    if mp.exists():
        M = load(mp)
        rows = []
        for n in ['fisheye', 'pinhole', 'mixed', 'mixed-swapped']:
            for k, v in sorted(M[n]['kinds'].items()):
                rows.append([LABELS[n], names[k], v['pairs'], v['native_matches'], v['native_gt4'],
                             v['brute_matches'], v['brute_gt4'], v['brute_gt4_when_native_missing']])
        t['matching'] = table(['实验', '影像对', '全部影像对', 'InsightAT 匹配', '其中动捕误差 ≤4 px',
                               'OpenCV 暴力匹配', '其中动捕误差 ≤4 px',
                               'InsightAT 未输出的影像对中，暴力匹配的 ≤4 px 数量'], rows)
        rows = []
        for k, label in [('fisheye', '鱼眼'), ('pinhole', '针孔')]:
            v = M['field_of_view'][k]
            fs = M[k]['features']
            rows.append([label, f(v['horizontal_deg'], 1), f(v['vertical_deg'], 1),
                         f(v['diagonal_deg'], 1), f(v['solid_angle_sr'], 2),
                         f(np.mean([x['features'] for x in fs]), 1)])
        t['fov'] = table(['相机', '水平视场 (°)', '垂直视场 (°)', '对角视场 (°)',
                          '立体角 (sr)', '每张影像平均特征数'], rows)
    return t


if __name__ == '__main__':
    t = generate()
    save(E / 'analysis/tables.json', t)
    (E / 'tables.md').write_text('\n\n'.join(f'<!-- {k} -->\n{v}' for k, v in t.items()) + '\n')
