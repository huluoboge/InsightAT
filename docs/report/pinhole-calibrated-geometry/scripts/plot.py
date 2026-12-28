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
methods = [('old-cpu', '现有 CPU', '#4c78a8'), ('old-cuda', '现有 CUDA', '#f58518'),
           ('new-cpu', '新 CPU', '#54a24b'), ('new-cuda', '新 CUDA', '#b279a2')]
fig, axes = plt.subplots(3, 2, figsize=(11, 11), constrained_layout=True)
metrics = [('final_registered', '最终注册影像数'),
           ('final_position_mm_rmse', '最终位置 RMSE (mm)'),
           ('geo_s', '几何验证耗时 (s)')]
for col, (ds, title) in enumerate([('euroc-v1-01', 'EuRoC V1_01'), ('euroc-v1-03', 'EuRoC V1_03')]):
    for row, (key, label) in enumerate(metrics):
        ax = axes[row, col]
        values = []
        for m, name, color in methods:
            ys = []
            for t in [16, 8, 4]:
                found = [r for r in rows if r['dataset'] == ds and r['method'] == m and r['threshold_px'] == t]
                y = found[0].get(key) if found else None
                ys.append(float('nan') if y is None else y)
            values += [y for y in ys if y == y and y > 0]
            ax.plot([0, 1, 2], ys, marker='o', label=name, color=color)
        ax.set_title(title)
        ax.set_xticks([0, 1, 2])
        ax.set_xticklabels(['16', '8', '4'])
        ax.set_xlabel('几何验证阈值 (px)')
        ax.set_ylabel(label)
        ax.grid(alpha=.25)
        if key != 'final_registered' and values and max(values)/min(values) > 10:
            ax.set_yscale('log')
            ax.yaxis.set_major_locator(FixedLocator([0.5, 1, 2, 5, 10, 20]))
            ax.yaxis.set_major_formatter(FuncFormatter(lambda v, pos: f'{v:g}'))
            ax.yaxis.set_minor_formatter(NullFormatter())
            ax.set_ylabel(label + '，对数坐标')
axes[0, 0].legend(ncol=2)
fig.savefig(out/'threshold-comparison.png', dpi=150)
plt.close(fig)
