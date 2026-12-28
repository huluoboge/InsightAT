#!/usr/bin/env python3
import json
from pathlib import Path

here = Path(__file__).resolve().parent
if (here/'summary.json').exists():
    root, summary, output = here, here/'summary.json', here/'tables.json'
    reports = lambda ds, k: root/'runs'/ds/k/'run-snapshot/incremental_sfm/final_refinement/report.json'
else:
    root = here.parent
    summary, output = root/'data/summary.json', root/'data/tables.json'

s = json.loads(summary.read_text())
DS = {'eth3d-office': 'ETH3D office', 'euroc-v1-01': 'EuRoC V1_01',
      'tumvi-room1': 'TUM-VI room1', 'tumvi-room1-wide': 'TUM-VI room1（110°）',
      'tumvi-mixed': '混合相机'}
V = {'baseline': '修改前默认', 'default': '修改后默认', 'default-record': '默认，仅记录',
     'default-reregister': '默认，仅重新注册', 'default-refine': '默认，仅高精度优化',
     'default-on': '默认，两项后处理', 'baseline-fisheye': '修改前鱼眼',
     'legacy-fisheye': '修改后旧式鱼眼输入', 'calibrated-off': '已知内参，关闭后处理',
     'calibrated': '已知内参，开启后处理', 'calibrated-cpu': '已知内参，CPU',
     'calibrated-legacy-cuda': '已知内参，原 CUDA'}
ST = {'off': '关闭', 'accepted': '接受', 'recorded': '仅记录', 'rolled_back': '回滚',
      'partially_accepted': '部分接受'}


def table(head, rows):
    return '\n'.join(['| ' + ' | '.join(head) + ' |',
                      '|' + '|'.join(['---'] * len(head)) + '|'] +
                     ['| ' + ' | '.join(str(x) for x in row) + ' |' for row in rows])


acc, res, post = [], [], []
for ds, d in s.items():
    for k, r in d['runs'].items():
        a, st = r['accuracy'], r['structure']
        acc.append([DS[ds], V[k], f"{r['registered']}/{r['input_images']}", st['points'],
                    st['observations'], f"{a['position_mm']['rmse']:.3f}",
                    f"{a['position_mm']['median']:.3f}", f"{a['rotation_deg']['median']:.3f}",
                    f"{st['reprojection_px']['median']:.3f}"])
        pt = r.get('postprocessing_seconds')
        t = r.get('timing', {})
        res.append([DS[ds], V[k], f"{t.get('geo', 0):.2f}", f"{t.get('incremental-sfm', 0):.2f}",
                    '—' if pt is None else f'{pt:.2f}', f"{r['wall_s']:.2f}",
                    f"{r['peak_rss_mib']:.1f}", f"{r['peak_gpu_mib']:.0f}"])
        c = r.get('checkpoint_comparison')
        if c:
            p = r['postprocessing']
            rr, hp = p['reregistration'], p['refinement']
            rrs = ST.get(rr['status'], rr['status'])
            if rr['status'] != 'off':
                rrs += f"（标记 {rr.get('flagged', 0)}，重注册 {rr.get('reregistered', 0)}）"
            hps = ST.get(hp['status'], hp['status'])
            if hp['status'] != 'off':
                hps += f"（{hp.get('accepted_rounds', 0)}/{hp.get('attempted_rounds', 0)} 轮）"
            post.append([DS[ds], V[k], f"{c['before']['position_mm']['rmse']:.3f}",
                         f"{c['after']['position_mm']['rmse']:.3f}",
                         f"{c['before']['position_mm']['median']:.3f}",
                         f"{c['after']['position_mm']['median']:.3f}", rrs, hps])

tables = dict(
    accuracy=table(['数据集', '方法', '注册影像', '三维点', '观测', '位置 RMSE (mm)',
                    '位置中位数 (mm)', '旋转中位数 (°)', '重投影中位数 (px)'], acc),
    resources=table(['数据集', '方法', '几何验证 (s)', '增量重建阶段 (s)', '其中后处理 (s)',
                     '完整流程 (s)', '峰值内存 (MiB)', '峰值显存 (MiB)'], res),
    postprocessing=table(['数据集', '方法', '处理前 RMSE (mm)', '处理后 RMSE (mm)',
                          '处理前中位数 (mm)', '处理后中位数 (mm)', '重新注册', '高精度优化'], post))
output.write_text(json.dumps(tables, ensure_ascii=False, indent=2) + '\n')
output.with_suffix('.md').write_text(
    '# 统一已知内参重建流程实验汇总\n\n## 精度\n\n' + tables['accuracy'] +
    '\n\n## 同一次运行中后处理前后的位置误差\n\n' + tables['postprocessing'] +
    '\n\n## 耗时与内存\n\n' + tables['resources'] + '\n')
