#!/usr/bin/env python3
"""Plot the 2026-12-27 fisheye results from the data stored in this directory."""
import csv, gzip, json
from collections import defaultdict
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager

HERE = Path(__file__).resolve().parent
OUT = HERE.parents[2] / 'assets/fisheye-2026-12-27'
OUT.mkdir(parents=True, exist_ok=True)
available = {f.name for f in font_manager.fontManager.ttflist}
for name in ['WenQuanYi Zen Hei', 'Noto Sans CJK SC', 'Noto Serif CJK SC', 'AR PL UMing CN', 'AR PL UMing TW MBE',
             'WenQuanYi Zen Hei', 'Droid Sans Fallback']:
    if name in available:
        plt.rcParams['font.sans-serif'] = [name]
        break
plt.rcParams['axes.unicode_minus'] = False

PAIRS = {
 1: ('dual-track-out-20261226/room1-full-A', 'fisheye-final-refinement-20261227/room1-combined'),
 2: ('dual-track-out-20261226/room2-full-A', 'fisheye-final-refinement-20261227/room2-combined'),
 4: ('fisheye-generalization-20261227/room4/baseline', 'fisheye-generalization-20261227/room4/combined'),
 6: ('fisheye-generalization-20261227/room6/baseline', 'fisheye-generalization-20261227/room6/combined'),
}
EXTRA = {
 'room2 额外一次全局 BA': 'fisheye-final-refinement-20261227/room2-ba',
 'room2 只重新注册': 'fisheye-final-refinement-20261227/room2-rereg',
 'room2 只高精度优化': 'fisheye-final-refinement-20261227/room2-high',
 'room4 从原结果重放': 'fisheye-generalization-20261227/room4/baseline-refined',
}
wanted = {x for p in PAIRS.values() for x in p} | set(EXTRA.values())
data = defaultdict(list)
for p in sorted(HERE.glob('per-frame-*.csv.gz')):
    with gzip.open(p, 'rt') as f:
        for r in csv.DictReader(f):
            if r['run'] in wanted and r['status'] == 'evaluated':
                data[r['run']].append([float(r[k]) for k in
                    ['time_s', 'position_error_mm', 'rotation_error_deg',
                     'aligned_x_m', 'aligned_y_m', 'mocap_x_m', 'mocap_y_m']])
data = {k: np.array(sorted(v)) for k, v in data.items()}

def save(fig, name):
    fig.tight_layout()
    fig.savefig(OUT / name, dpi=140)
    plt.close(fig)

fig, axes = plt.subplots(4, 2, figsize=(13, 12))
for row, (k, (b, a)) in enumerate(PAIRS.items()):
    for col, (idx, label) in enumerate([(1, '位置误差 (mm)'), (2, '旋转误差 (°)')]):
        ax = axes[row, col]
        ax.plot(data[b][:, 0], data[b][:, idx], label='原直接匹配', color='#c44e52', lw=.9, alpha=.85)
        ax.plot(data[a][:, 0], data[a][:, idx], label='重新注册 + 高精度优化', color='#1f6fb2', lw=.9)
        ax.set_title(f'room{k}：{label}')
        ax.set_xlabel('采集时间 (s)')
        ax.set_ylabel(label)
        ax.grid(alpha=.25)
        ax.legend(loc='upper right', fontsize=8)
save(fig, '01-pose-errors-over-time.png')

fig, axes = plt.subplots(4, 2, figsize=(11, 17))
for row, (k, pair) in enumerate(PAIRS.items()):
    for col, run in enumerate(pair):
        ax = axes[row, col]
        v = data[run]
        ax.plot(v[:, 5], v[:, 6], color='#cccccc', lw=.7, zorder=1)
        sc = ax.scatter(v[:, 5], v[:, 6], c=v[:, 1], s=7, cmap='turbo', vmin=0, vmax=25, zorder=2)
        ax.set_title(f"room{k}：" + ('原直接匹配' if col == 0 else '重新注册 + 高精度优化'))
        ax.set_xlabel('动捕 x (m)')
        ax.set_ylabel('动捕 y (m)')
        ax.set_aspect('equal', adjustable='datalim')
        ax.grid(alpha=.25)
fig.tight_layout(rect=(0, 0, .91, 1))
cax = fig.add_axes([.925, .15, .015, .7])
fig.colorbar(sc, cax=cax, label='位置误差 (mm)，≥25 mm 使用同一颜色', extend='max')
fig.savefig(OUT / '02-spatial-errors.png', dpi=140)
plt.close(fig)

fig, axes = plt.subplots(1, 2, figsize=(13, 4.8))
b, a = PAIRS[2]
series = [('原直接匹配', b), ('额外一次全局 BA', EXTRA['room2 额外一次全局 BA']),
          ('只重新注册', EXTRA['room2 只重新注册']),
          ('只高精度优化', EXTRA['room2 只高精度优化']), ('组合方案', a)]
for name, run in series:
    e = np.sort(data[run][:, 1])
    axes[0].plot(e, np.arange(1, len(e)+1)/len(e), label=name)
axes[0].set_xscale('log')
axes[0].set_title('room2 消融实验：位置误差累计分布')
axes[0].set_xlabel('位置误差 (mm)')
axes[0].set_ylabel('累计比例')
b4, a4 = PAIRS[4]
for name, run in [('原直接匹配', b4), ('端到端组合方案', a4),
                  ('从原结果重放组合方案', EXTRA['room4 从原结果重放'])]:
    m = data[run][:, 0] <= 16
    axes[1].plot(data[run][m, 0], data[run][m, 1], label=name, lw=1)
axes[1].set_title('room4 前 16 秒：重新注册的作用')
axes[1].set_xlabel('采集时间 (s)')
axes[1].set_ylabel('位置误差 (mm)')
for ax in axes:
    ax.grid(alpha=.25)
    ax.legend(fontsize=8)
save(fig, '03-ablation-and-room4-reregistration.png')

runs = {r['run']: r for r in json.loads((HERE/'runs.json').read_text())}
fig, axes = plt.subplots(1, 2, figsize=(12, 4.8))
x = np.arange(4)
for j, (label, color) in enumerate([('原直接匹配', '#c44e52'), ('重新注册 + 高精度优化', '#1f6fb2')]):
    for ax, key in zip(axes, ['wall_s', 'peak_rss_gib']):
        vals = [runs[PAIRS[k][j]][key] for k in PAIRS]
        bars = ax.bar(x + (j-.5)*.38, vals, .38, label=label, color=color)
        ax.bar_label(bars, fmt='%.2f' if key == 'peak_rss_gib' else '%.0f', fontsize=8)
for ax, title in zip(axes, ['进程耗时 (s)', '峰值内存 (GiB)']):
    ax.set_xticks(x)
    ax.set_xticklabels([f'room{k}' for k in PAIRS])
    ax.set_title(title)
    ax.grid(axis='y', alpha=.25)
    ax.legend(fontsize=8)
fig.suptitle('room1、room2 的组合方案从保存结果重放；room4、room6 为端到端运行', fontsize=10)
save(fig, '04-time-and-memory.png')

c = json.loads((HERE/'consistency-breakdown.json').read_text())
fig, ax = plt.subplots(figsize=(12, 5))
labels, bottom = [], np.zeros(8)
groups = [(k, s) for k in PAIRS for s in ['before', 'after']]
labels = [f"room{k}\n{'优化前' if s == 'before' else '优化后'}" for k, s in groups]
parts = [
 ('主要三维点', '#4c9f70', lambda o: o['primary']['count']),
 ('次要三维点', '#e5ae38', lambda o: o['secondary']['count']),
 ('低视差', '#9467bd', lambda o: o['low_parallax']['count']),
 ('未解释：有效动捕观测少于 3 个', '#8da0cb', lambda o: o['unexplained']['mocap_track_lt3']),
 ('未解释：有效动捕观测至少 3 个', '#c44e52', lambda o: o['unexplained']['mocap_track_ge3']),
]
for name, color, fn in parts:
    vals = np.array([100*fn(c[f'room{k}-{s}'])/c[f'room{k}-{s}']['evaluated'] for k, s in groups])
    ax.bar(labels, vals, bottom=bottom, label=name, color=color)
    bottom += vals
ax.set_ylim(85, 100.2)
ax.set_ylabel('占参与评估观测的比例 (%)')
ax.set_title('动捕一致性分类（纵轴从 85% 开始）')
ax.legend(loc='upper center', bbox_to_anchor=(.5, -.13), ncol=3, fontsize=8)
save(fig, '05-mocap-consistency.png')
print('font:', plt.rcParams['font.sans-serif'][0])
