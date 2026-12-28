#!/usr/bin/env python3
"""Plot archived mixed-camera registration and accuracy results."""
import csv
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.colors import ListedColormap
from matplotlib.patches import Patch

root = Path(__file__).resolve().parent.parent
out = root / 'figures'
out.mkdir(exist_ok=True)
for f in font_manager.findSystemFonts():
    if 'NotoSansCJK' in f:
        font_manager.fontManager.addfont(f)
plt.rcParams['font.sans-serif'] = ['Noto Sans CJK SC', 'Noto Sans CJK JP', 'Noto Sans CJK TC',
                                   'NSimSun']
plt.rcParams['axes.unicode_minus'] = False
plt.rcParams['text.parse_math'] = False

runs = [
    ('fisheye', '纯鱼眼'),
    ('mixed', '混合，原相机分配'),
    ('pinhole', '纯针孔'),
    ('mixed-swapped', '混合，交换两种相机'),
    ('mixed-chrono', '混合，按时间交替'),
    ('mixed-chrono-swapped', '混合，按时间交替并交换'),
    ('mixed-pinhole-10', '混合，10 张针孔'),
    ('mixed-pinhole-30', '混合，30 张针孔'),
    ('mixed-wide-pinhole', '混合，宽视场针孔'),
    ('pinhole-wide', '纯针孔，宽视场'),
    ('ablation-threshold-20', '注册阈值 20'),
    ('ablation-threshold-6', '注册阈值 6'),
]

with open(root / 'data/per_image.csv', newline='') as f:
    per_image = list(csv.DictReader(f))
with open(root / 'data/summary.csv', newline='') as f:
    summary = {r['run']: r for r in csv.DictReader(f)}

grid = {(r['run'], int(r['time'])): r for r in per_image}
colors = ['#4c78a8', '#72b7b2', '#e45756']
values = []
for name, _ in runs:
    row = []
    for t in range(40):
        r = grid[(name, t)]
        row.append(2 if r['registered'] == '0' else (0 if r['camera'] == 'F' else 1))
    values.append(row)

fig, ax = plt.subplots(figsize=(15, 6.4), constrained_layout=True)
ax.imshow(values, cmap=ListedColormap(colors), vmin=0, vmax=2, aspect='auto')
for y, (name, _) in enumerate(runs):
    for t in range(40):
        r = grid[(name, t)]
        label = r['camera'] if r['registered'] == '1' else '×'
        ax.text(t, y, label, ha='center', va='center', fontsize=8,
                color='black' if values[y][t] == 1 else 'white')
ax.set_xticks(range(40))
ax.set_yticks(range(len(runs)))
ax.set_yticklabels([f'{label}（{summary[name]["registered"]}/40）' for name, label in runs])
ax.set_xlabel('按时间排序的影像序号')
ax.set_title('不同相机分配和注册阈值下的逐影像注册结果')
ax.set_xticks([x - .5 for x in range(1, 40)], minor=True)
ax.set_yticks([y - .5 for y in range(1, len(runs))], minor=True)
ax.grid(which='minor', color='white', linewidth=1)
ax.tick_params(which='minor', length=0)
ax.legend(handles=[Patch(color=colors[0], label='已注册鱼眼（F）'),
                   Patch(color=colors[1], label='已注册针孔（P）'),
                   Patch(color=colors[2], label='未注册（×）')],
          loc='upper center', bbox_to_anchor=(.5, -.12), ncol=3, frameon=False)
fig.savefig(out / 'registration.png', dpi=150)
plt.close(fig)

fig, axes = plt.subplots(2, 1, figsize=(15, 8), sharex=True, constrained_layout=True)
for ax, (name, label) in zip(axes, [
        (['fisheye', 'mixed', 'pinhole', 'mixed-swapped'], '主要对照实验'),
        (['ablation-historical-fixed', 'ablation-threshold-20', 'ablation-threshold-12',
          'ablation-threshold-6'], '降低注册阈值')]):
    labels = dict(runs)
    labels.update({'ablation-historical-fixed': '注册阈值 30',
                   'ablation-threshold-12': '注册阈值 12'})
    for n in name:
        xs, ys = [], []
        for t in range(40):
            r = grid[(n, t)]
            xs.append(t)
            ys.append(float(r['position_mm']) if r['registered'] == '1' else float('nan'))
        ax.plot(xs, ys, marker='o', markersize=3.5, linewidth=1.2, label=labels[n])
    ax.axvspan(24.5, 39.5, color='#eeeeee', zorder=-1)
    ax.set_ylabel('位置误差 (mm)')
    ax.set_title(label)
    ax.grid(axis='y', alpha=.3)
    ax.legend(ncol=4, loc='upper left', frameon=False)
axes[1].set_xticks(range(40))
axes[1].set_xlim(-.5, 39.5)
axes[1].set_xlabel('按时间排序的影像序号（灰色区域为时间序号 25–39）')
fig.savefig(out / 'position-errors.png', dpi=150)
plt.close(fig)
