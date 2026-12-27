#!/usr/bin/env python3
import json
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.ticker import FixedLocator, FuncFormatter, NullFormatter

here = Path(__file__).resolve().parent
if (here/'summary.json').exists():
    source, out = here/'summary.json', here/'figures'
else:
    source, out = here.parent/'data/summary.json', here.parent/'figures'
out.mkdir(exist_ok=True)
for f in font_manager.findSystemFonts():
    if 'NotoSansCJK' in f or 'NotoSansCJKsc' in f:
        font_manager.fontManager.addfont(f)
plt.rcParams['font.sans-serif'] = ['Noto Sans CJK SC', 'Noto Sans CJK JP', 'Noto Sans CJK TC', 'NSimSun']
plt.rcParams['axes.unicode_minus'] = False
plt.rcParams['text.parse_math'] = False
rows = json.loads(source.read_text())
datasets = [('euroc-v1-01', 'EuRoC\nV1_01'), ('euroc-v1-03', 'EuRoC\nV1_03'),
            ('tumvi-room1', 'TUM-VI\nroom1\n默认视场'),
            ('tumvi-room1-wide', 'TUM-VI\nroom1\n110°'),
            ('tumvi-room4-wide', 'TUM-VI\nroom4\n110°'),
            ('tumvi-room1-rear', 'TUM-VI\nroom1\n重新提取')]
methods = [('cpu', 'CPU', '#4c78a8'), ('cuda', '原 CUDA', '#f58518'),
           ('bearing-cuda', '新 CUDA', '#54a24b')]
fig, axes = plt.subplots(2, 2, figsize=(13, 8.5), constrained_layout=True)
metrics = [
 (16, 'final_position_mm_rmse', '最终位置 RMSE (mm)，阈值 16 px'),
 (4, 'final_position_mm_rmse', '最终位置 RMSE (mm)，阈值 4 px'),
 (16, 'geo_repeat_median_s', '几何验证耗时中位数 (s)，对数坐标'),
 (16, 'geo_repeat_median_mib', '几何验证峰值内存 (MiB)'),
]
for ax, (threshold, key, title) in zip(axes.flat, metrics):
    for j, (m, label, color) in enumerate(methods):
        ys = []
        for ds, _ in datasets:
            found = [r for r in rows if r['dataset'] == ds and r['method'] == m and
                     r['threshold_px'] == threshold]
            y = found[0].get(key) if found else None
            ys.append(float('nan') if y is None else y)
        ax.bar([i+(j-1)*.26 for i in range(len(datasets))], ys, width=.26,
               label=label, color=color)
    ax.set_xticks(range(len(datasets)))
    ax.set_xticklabels([d[1] for d in datasets], fontsize=9)
    ax.set_title(title)
    ax.grid(axis='y', alpha=.25)
    ax.set_axisbelow(True)
    if key == 'geo_repeat_median_s':
        ax.set_yscale('log')
        ax.yaxis.set_major_locator(FixedLocator([.2, .5, 1, 2, 5, 10, 20, 50, 100]))
        ax.yaxis.set_major_formatter(FuncFormatter(lambda v, pos: f'{v:g}'))
        ax.yaxis.set_minor_formatter(NullFormatter())
axes[0, 0].legend(ncol=3)
fig.savefig(out/'bearing-comparison.png', dpi=150)
plt.close(fig)

fig, ax = plt.subplots(figsize=(12, 3.2), constrained_layout=True)
ax.set_xlim(0, 12)
ax.set_ylim(0, 3)
ax.axis('off')
steps = [
 '已知内参和畸变\n像素映射为三维视线',
 'GPU 八点法\n生成候选本质矩阵',
 'GPU 原图像素误差\n筛选内点并重估',
 'GPU 分解本质矩阵\n三维视线三角化',
 '按本质矩阵录取\n影像对并建立轨迹',
]
for i, text in enumerate(steps):
    x = .1+i*2.4
    ax.add_patch(plt.Rectangle((x, .85), 2.05, 1.3, facecolor='#e8f0f8',
                               edgecolor='#4c78a8', linewidth=1.2))
    ax.text(x+1.025, 1.5, text, ha='center', va='center', fontsize=10)
    if i < len(steps)-1:
        ax.annotate('', xy=(x+2.38, 1.5), xytext=(x+2.07, 1.5),
                    arrowprops=dict(arrowstyle='->', color='#333333'))
fig.savefig(out/'bearing-pipeline.png', dpi=150)
plt.close(fig)
