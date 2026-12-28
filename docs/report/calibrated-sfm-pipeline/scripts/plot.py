#!/usr/bin/env python3
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager

here = Path(__file__).resolve().parent
root = here.parent
out = root/'figures'
out.mkdir(exist_ok=True)
for f in font_manager.findSystemFonts():
    if 'NotoSansCJK' in f:
        font_manager.fontManager.addfont(f)
plt.rcParams['font.sans-serif'] = ['Noto Sans CJK SC', 'Noto Sans CJK JP', 'Noto Sans CJK TC',
                                   'NSimSun']
plt.rcParams['axes.unicode_minus'] = False
plt.rcParams['text.parse_math'] = False


def pipeline():
    fig, ax = plt.subplots(figsize=(12, 5.2), constrained_layout=True)
    ax.set_xlim(0, 12)
    ax.set_ylim(0, 5.2)
    ax.axis('off')

    def box(x, y, w, h, text, color='#e8f0f8'):
        ax.add_patch(plt.Rectangle((x, y), w, h, facecolor=color, edgecolor='#4c6278',
                                   linewidth=1.1))
        ax.text(x+w/2, y+h/2, text, ha='center', va='center', fontsize=10)

    def arrow(a, b, dashed=False):
        ax.annotate('', xy=b, xytext=a,
                    arrowprops=dict(arrowstyle='->', color='#333333', lw=1.1,
                                    ls='--' if dashed else '-'))

    box(.1, 3.65, 2.0, 1.1, '影像与\n可选相机标定')
    box(2.65, 3.95, 4.25, .95, '默认策略：估计内参\n原有几何验证、建轨和增量重建')
    box(2.65, 2.75, 4.25, .95, '已知内参策略：三维视线几何验证\n分层轨迹、直接匹配选图和增量重建', '#e5f2e5')
    box(7.45, 3.35, 1.9, 1.1, '增量重建结束\n保存检查点（可选）', '#fff3d6')
    box(9.85, 3.35, 2.05, 1.1, '重新注册\n不稳定影像', '#fde9dc')
    box(9.85, 1.45, 2.05, 1.25, '重新验证匹配\n重建轨迹\n全局优化', '#fde9dc')
    box(7.45, 1.45, 1.9, 1.25, '逐轮验收\n失败则回滚', '#fde9dc')
    box(4.75, 1.45, 2.15, 1.25, '最终重建\n与结果记录', '#fff3d6')

    arrow((2.1, 4.35), (2.65, 4.42))
    arrow((2.1, 4.0), (2.65, 3.25))
    arrow((6.9, 4.42), (7.45, 4.1))
    arrow((6.9, 3.25), (7.45, 3.7))
    arrow((9.35, 3.9), (9.85, 3.9))
    arrow((10.87, 3.35), (10.87, 2.7))
    arrow((9.85, 2.07), (9.35, 2.07))
    arrow((7.45, 2.07), (6.9, 2.07))
    ax.text(5.82, .85, '关闭后处理时，增量重建结果直接作为最终输出；两个后处理阶段可独立开启',
            ha='center', va='center', fontsize=10)
    fig.savefig(out/'pipeline.svg')
    fig.savefig(out/'pipeline.png', dpi=150)
    plt.close(fig)


def comparison():
    p = root/'data/summary.json'
    if not p.exists():
        return
    s = json.loads(p.read_text())
    datasets = [('eth3d-office', 'ETH3D\noffice'), ('euroc-v1-01', 'EuRoC\nV1_01'),
                ('tumvi-room1', 'TUM-VI\nroom1'), ('tumvi-room1-wide', 'TUM-VI\nroom1\n110°'),
                ('tumvi-mixed', '混合相机')]
    methods = [
        ('原有流程', '#8c8c8c', ['baseline', 'baseline-fisheye']),
        ('已知内参，关闭后处理', '#4c78a8', ['calibrated-off']),
        ('已知内参，开启后处理', '#54a24b', ['calibrated']),
    ]
    metrics = [
        (lambda r: r['common_accuracy']['position_mm']['rmse'], '共同影像位置 RMSE (mm)'),
        (lambda r: r['wall_s'], '完整流程耗时 (s)'),
        (lambda r: r['peak_rss_mib'], '峰值主机内存 (MiB)'),
        (lambda r: r['structure']['points'], '稀疏三维点数量'),
    ]
    fig, axes = plt.subplots(2, 2, figsize=(12, 8), constrained_layout=True)
    for ax, (fn, title) in zip(axes.flat, metrics):
        for j, (label, color, keys) in enumerate(methods):
            ys = []
            for ds, _ in datasets:
                runs = s.get(ds, {}).get('runs', {})
                r = next((runs[k] for k in keys if k in runs), None)
                try:
                    ys.append(float(fn(r)))
                except (TypeError, KeyError):
                    ys.append(float('nan'))
            ax.bar([i+(j-1)*.26 for i in range(len(datasets))], ys, width=.26,
                   label=label, color=color)
        ax.set_xticks(range(len(datasets)))
        ax.set_xticklabels([d[1] for d in datasets], fontsize=9)
        ax.set_title(title)
        ax.grid(axis='y', alpha=.25)
        ax.set_axisbelow(True)
    axes[0, 0].legend(fontsize=9)
    fig.savefig(out/'comparison.png', dpi=150)
    plt.close(fig)


if __name__ == '__main__':
    pipeline()
    comparison()
