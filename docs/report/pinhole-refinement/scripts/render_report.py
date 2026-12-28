#!/usr/bin/env python3
from tables import *
from archive import OUT

def main():
    T = load(W/'tables.json')
    R = {n: load(W/n/'evaluation/results.json') for n in MAIN}
    S = load(W/'supplement-summary.json')
    env = load(OUT/'data/environment.json')
    T.update(cpu=env['cpu'], cpus=str(env['logical_cpus']), gpu=env['gpu'].split(',')[0])

    rows = []
    for n in MAIN:
        r = R[n]['runs']
        rows.append([n] + [f(r[g]['accuracy']['position_mm']['rmse']) for g in ['A','H','G','B']]
                    + [f(r[g]['resources']['reconstruction_s']) for g in ['A','G']])
    T['cross'] = table(['数据集','A 原有 / CUDA mm','H 原有 / CPU mm','G 新策略 / CUDA mm',
                        'B 新策略 / CPU mm','A 几何至重建 s','G 几何至重建 s'], rows)

    rows = []
    diag = load(W/'diagnostic/results.json')
    for n in MAIN:
        for g in ['D','F']:
            for a in diag[n][g]['acceptance']:
                rows.append([n,g,a['holdout_count'],f(a['holdout_before_mean'],3),
                             f(a['holdout_after_mean'],3),f(a['holdout_limit'],3),
                             f(a['other_before_mean'],3),f(a['other_after_mean'],3),
                             f"{a['before_observations']} → {a['after_observations']}"])
    T['diagnostic'] = table(['数据集','组别','留出观测','留出前 px','留出后 px','允许上限 px',
                             '其余观测前 px','其余观测后 px','候选结果的观测数变化'], rows)

    rows = []
    for n in MAIN:
        for k, label in [('schedule-4px','4 px 方案'),('G-final','G-final')]:
            x = S[n][k]
            rounds = x['refinement']['rounds']
            rows.append([n,label,x['registered'],f(x['rmse_mm']),f(x['median_mm']),
                         f(x['time_s']),f(x['memory_mib'],1),
                         f"{sum(bool(a['accepted']) for a in rounds)}/{len(rounds)}"])
    T['supplement'] = table(['数据集','实验','注册','位置 RMSE mm','位置中位数 mm','进程耗时 s',
                             '峰值内存 MiB','高精度接受轮数'], rows)

    rows = []
    for n in ['eth3d-office','euroc-v1-01']:
        for k, label in [('main','主实验，种子 1'),('repeat-seed-1','重复，种子 1'),
                         ('repeat-seed-2','重复，种子 2')]:
            for g in ['A','B','E']:
                if k == 'main':
                    r = R[n]['runs'][g]
                    reg, rmse = r['registered'], r['accuracy']['position_mm']['rmse']
                    t, mem = r['resources']['sfm_s'], r['resources']['sfm_peak_rss_mib']
                else:
                    r = S[n][k][g]
                    reg, rmse, t, mem = r['registered'], r['rmse_mm'], r['time_s'], r['memory_mib']
                rows.append([n,label,g,reg,f(rmse),f(t),f(mem,1)])
    T['repeats'] = table(['数据集','运行','组别','注册','位置 RMSE mm','重建耗时 s','峰值内存 MiB'], rows)

    rows = []
    for n in ['euroc-v1-01','euroc-v1-03']:
        b = R[n]['runs']['B']
        z = S[n]['no-distortion']
        rows.append([n,'使用已知畸变',b['registered'],f(b['accuracy']['position_mm']['rmse']),
                     f(b['accuracy']['rotation_deg']['median'],3),
                     f(b['structure']['reprojection_px']['median'],3)])
        rows.append([n,'畸变设为零',z['registered'],f(z['rmse_mm']),
                     f(z['rotation_median_deg'],3),f(z['reprojection_median_px'],3)])
    T['distortion'] = table(['数据集','设置','注册','位置 RMSE mm','旋转中位数 °','重投影中位数 px'], rows)

    reg = load(W/'regression/results.json')
    oldrep = reg['fisheye_incremental_repeat']['aligned_position_rmse']
    diff = reg['fisheye_incremental_aligned']['aligned_position_rmse']
    T['regression'] = f"""- 默认针孔：office 上不启用新开关，新旧程序生成的轨迹文件和直接匹配图逐字节一致，重建位姿和相机参数完全一致。
- 鱼眼轨迹：room1 的 120 张影像上，新旧程序生成的分层轨迹和直接匹配图逐字节一致。
- 鱼眼重建：新旧程序独立运行都注册了 120 张影像，但位姿不同。增量结果对齐后的位置差异 RMSE，新旧程序之间为 {diff:.4f} 个重建单位，旧程序自身重复运行之间为 {oldrep:.4f} 个重建单位。旧程序的完整运行接受了三轮高精度优化，新程序的独立运行在第一轮回滚。
- 鱼眼同一检查点：旧程序保存一个检查点后，新旧程序分别重放最终重新注册和高精度优化，两者都接受三轮高精度优化，相机中心最大差异为 1.7×10⁻¹⁵。因此，独立运行的差异来自鱼眼增量重建本身的非确定性。
- 参数检查：针孔项目未启用新开关时请求最终重新注册、针孔项目在按需增量模式下启用新开关、鱼眼项目启用针孔开关，这三种情况都被拒绝。
- 单元测试：新旧程序的 `test_fisheye_final_refinement` 均通过。本次没有运行完整的 CTest。"""

    text = (W/'report-template.md').read_text()
    for k, v in T.items():
        text = text.replace('{{'+k+'}}', v)
    import re
    assert not re.findall(r'\{\{\w+\}\}', text), re.findall(r'\{\{\w+\}\}', text)
    (OUT/'pinhole-refinement-experiments.md').write_text(text)

    def compact_resources():
        rows = []
        for n in MAIN:
            for g in GROUPS:
                r = R[n]['runs'][g]
                a, t = r['accuracy'], r['resources']
                rows.append([n,g,f"{r['registered']}/{r['input_images']}",
                             f(a['position_mm']['rmse']),f(a['position_mm']['median']),
                             f(a['rotation_deg']['median'],3),f(t['sfm_s']),
                             f(t['reconstruction_s']),f(t['total_s']),f(t['sfm_peak_rss_mib'],1)])
        return table(['数据集','组别','注册','位置 RMSE mm','位置中位数 mm','旋转中位数 °',
                      '重建 s','几何至重建 s','含共享前端 s','重建峰值 MiB'], rows)

    journal = f"""# 针孔相机使用鱼眼重建策略的耗时和精度对比

日期：2026-12-27。完整报告见 [针孔相机使用鱼眼重建策略的评测](../report/pinhole-refinement/pinhole-refinement-experiments.md)，原始数据见 [报告索引](../report/pinhole-refinement/README.md)。

使用 recon 已有的 ETH3D 四个无畸变场景和 EuRoC 两段带畸变序列，共 411 张影像。固定已知内参和畸变，真值只用于评估。基线为 `0fff148`，适配提交为 `fff80bb`。实验串行运行，4 个线程，`nice 10`。

- A：原有针孔流程，CUDA 几何验证。
- B：新策略增量部分，CPU PoseLib 几何验证。
- C、D、E、F：从 B 的同一检查点分别只做重新注册、只做高精度优化、两者组合、只增加一次全局 BA。
- G：新策略增量部分，CUDA 几何验证。
- H：原有针孔流程，CPU PoseLib 几何验证。

C–F 的重建耗时为 B 加重放耗时。“几何至重建”包括几何验证、建轨和重建。

{compact_resources()}

## 结论

B 在 ETH3D 四个场景上的位置 RMSE 低于 A，在 EuRoC V1_01 上略高。EuRoC V1_03 使用 CPU 几何验证时，B 和 H 都出现发散相机；C 和 E 通过重新注册纠正了其中大部分，但注册数仍为 97/120。高精度优化在五个数据集上全部回滚，只在 EuRoC V1_03 的组合方案中接受了一轮。

G 在六个数据集上从几何验证到重建结束都比 A 快。建议针孔默认流程保持不变，试用新策略时搭配 CUDA 几何验证。

## 补充实验

{T['supplement']}

### 重复运行

{T['repeats']}

### 忽略畸变

{T['distortion']}
"""
    (OUT.parents[1]/'journal/2026-12-27-pinhole-refinement-evaluation.md').write_text(journal)

if __name__ == '__main__':
    main()
