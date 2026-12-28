#!/usr/bin/env python3
from evaluate import *
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager

MEDIA = Path('/run/user/1000/cursor_agent_stores/bc-15321764-1267-47d4-b5f9-05db552b423c/files/media/pinhole-refinement')
MEDIA.mkdir(parents=True, exist_ok=True)
for f in font_manager.findSystemFonts():
    if 'NotoSansCJK' in f or 'NotoSansCJKsc' in f:
        font_manager.fontManager.addfont(f)
plt.rcParams['font.sans-serif'] = ['Noto Sans CJK SC', 'Noto Sans CJK JP', 'Noto Sans CJK TC', 'NSimSun']
plt.rcParams['axes.unicode_minus'] = False

LABELS = {
 'eth3d-office': 'ETH3D office', 'eth3d-kicker': 'ETH3D kicker',
 'eth3d-courtyard': 'ETH3D courtyard', 'eth3d-facade': 'ETH3D facade',
 'euroc-v1-01': 'EuRoC V1_01', 'euroc-v1-03': 'EuRoC V1_03'}
COLORS = dict(A='#4c78a8', B='#f58518', C='#54a24b', D='#b279a2',
              E='#e45756', F='#9d9d9d', G='#72b7b2', H='#8c6d31')

def main():
    data = {n: load(W/n/'evaluation/results.json') for n in MAIN}
    groups = ['A', 'B', 'C', 'D', 'E']
    x = np.arange(len(MAIN))
    width = .15

    fig, axes = plt.subplots(3, 1, figsize=(12, 12), constrained_layout=True)
    for j, g in enumerate(groups):
        pos = x + (j-2)*width
        rmse = [data[n]['runs'][g]['accuracy']['position_mm']['rmse'] for n in MAIN]
        times = [data[n]['runs'][g]['resources']['reconstruction_s'] for n in MAIN]
        mem = [data[n]['runs'][g]['resources']['sfm_peak_rss_mib'] for n in MAIN]
        axes[0].bar(pos, rmse, width, label=g, color=COLORS[g])
        axes[1].bar(pos, times, width, label=g, color=COLORS[g])
        axes[2].bar(pos, mem, width, label=g, color=COLORS[g])
    axes[0].set_yscale('log')
    axes[0].set_ylabel('位置 RMSE (mm，对数坐标)')
    axes[1].set_ylabel('几何验证、建轨与重建耗时 (s)')
    axes[2].set_ylabel('重建进程峰值内存 (MiB)')
    for ax in axes:
        ax.set_xticks(x, [LABELS[n] for n in MAIN])
        ax.grid(axis='y', alpha=.25)
        ax.set_axisbelow(True)
    axes[0].legend(ncol=5, title='A 原有针孔；B 新策略增量；C 重新注册；D 高精度优化；E 两者组合')
    fig.savefig(MEDIA/'comparison.png', dpi=150)
    plt.close(fig)

    fig, axes = plt.subplots(2, 3, figsize=(14, 8), constrained_layout=True)
    for ax, n in zip(axes.flat, MAIN):
        d = W/n
        gt = load(d/'evaluation/ground_truth.json')
        names = sorted(gt)
        for g in ['A', 'B', 'E', 'G']:
            a = data[n]['runs'][g].get('accuracy')
            if not a:
                continue
            vals = [a['per_image'][k]['position_mm'] if k in a['per_image'] else np.nan
                    for k in names]
            ax.plot(range(1, len(names)+1), vals, color=COLORS[g], label=g,
                    lw=1.3, marker='.', ms=3, alpha=.85)
        ax.set_title(LABELS[n])
        ax.set_xlabel('按文件名排序的有真值影像序号')
        ax.set_ylabel('位置误差 (mm)')
        ax.grid(alpha=.2)
        if n == 'euroc-v1-03':
            ax.set_yscale('log')
            ax.set_ylabel('位置误差 (mm，对数坐标)')
    handles, labels = axes.flat[0].get_legend_handles_labels()
    fig.legend(handles, labels, loc='outside upper center', ncol=4)
    fig.savefig(MEDIA/'per-image-errors.png', dpi=150)
    plt.close(fig)

    fig, axes = plt.subplots(2, 3, figsize=(14, 7), constrained_layout=True)
    for ax, n in zip(axes.flat, MAIN):
        vals = [data[n]['runs'][g]['accuracy']['position_mm']['rmse'] for g in ['A','H','G','B']]
        ax.bar(['A\n原有 / CUDA', 'H\n原有 / CPU', 'G\n新策略 / CUDA', 'B\n新策略 / CPU'],
               vals, color=[COLORS[g] for g in ['A','H','G','B']])
        ax.set_title(LABELS[n])
        ax.set_ylabel('位置 RMSE (mm)')
        if max(vals) > 200:
            ax.set_yscale('log')
        for i, v in enumerate(vals):
            ax.text(i, v, f'{v:.1f}', ha='center', va='bottom', fontsize=8)
        ax.margins(y=.15)
        ax.grid(axis='y', alpha=.2)
        ax.set_axisbelow(True)
    fig.savefig(MEDIA/'geometry-cross-comparison.png', dpi=150)
    plt.close(fig)

    import cv2
    fig, axes = plt.subplots(2, 3, figsize=(12, 5.8), constrained_layout=True)
    for ax, n in zip(axes.flat, MAIN):
        files = sorted((W/n/'images').iterdir())
        im = cv2.imread(str(files[len(files)//2]))
        ax.imshow(cv2.cvtColor(im, cv2.COLOR_BGR2RGB))
        ax.set_title(LABELS[n] + ('（带畸变）' if n.startswith('euroc') else '（已去畸变）'))
        ax.axis('off')
    fig.savefig(MEDIA/'dataset-samples.png', dpi=130)
    plt.close(fig)

if __name__ == '__main__':
    main()
