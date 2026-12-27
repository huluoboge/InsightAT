# 鱼眼轨迹模式

> 2026-12-27 归档：[2026-12-27 鱼眼重建技术报告](../report/fisheye-2026-12-27/README.md) · [dual-track-out-20261226.tar.xz](../report/fisheye-2026-12-27/data/dual-track-out-20261226.tar.xz) · [精度评估口径与动捕一致性](../report/fisheye-2026-12-27/evaluation.md)。

鱼眼增量重建通过 `--track-mode prebuilt|incremental` 选择轨迹模式。默认是 `prebuilt`。两种模式共用鱼眼相机模型、PnP、BA、`TrackStore` 和输出格式。透视、混合相机和全景项目使用原有流程，显式指定 `incremental` 会报错。

## 命令

```bash
# 默认模式：预先生成轨迹，重建中拆分和合并
isat_incremental_sfm -t room.isat_tracks -p images_all.json -m geo/pairs.json -g geo \
  -o out_prebuilt --verified-matches room.isat_cg --logical-tracks --fix-intrinsics

# 按需模式：注册影像后建立三维点
isat_incremental_sfm -t room.isat_tracks -p images_all.json -m geo/pairs.json -g geo \
  -o out_incremental --verified-matches room.isat_cg --track-mode incremental --fix-intrinsics
```

`--logical-tracks` 只用于 `prebuilt`，与 `incremental` 同时使用会报错。`isat_sfm` 和 `isat_seed_eval` 会把模式及相关参数传给增量重建。`isat_sfm` 的按需模式将中间结果写入工作目录下的 `incremental_tracks/`。切换模式时从原始输入重新开始，使用不同的输出目录。

当前按需模式从初始 `.isat_tracks` 提取特征目录，只保留影像、特征编号、像素坐标和尺度，并沿用其中的视图图。独立生成特征目录的预处理和 GUI 模式选择尚未实现。

## 两种模式

`PrebuiltTrackStrategy` 按原顺序调用现有的初始化、选图、PnP、三角化和重三角化函数。普通并查集、不带 `--logical-tracks` 的流程和两视图选图仍然可用。

`IncrementalTrackStrategy` 从直接匹配估计初始位姿。注册新影像时，一个特征可以对应多个三维点，去重后全部交给 PnP；求出位姿后，为每个特征选择误差最小的三维点，并按不同特征统计内点数。随后先延续已有三维点，再用剩余特征创建新点，并递归处理未分配特征。

按需模式保证每个 `(image, feature)` 最多对应一个有效观测，每个三维点在同一影像中最多有一个观测。BA 删除的观测会同步移除，特征回到未分配集合，之后可以加入其他三维点或创建新点。三维点编号不重复使用。补全沿匹配图做广度优先搜索；合并允许连接不同来源的三维点。每次注册后的补全和合并只从新加入的观测开始搜索；重建规模增长约 50% 后的下一次检查，以及最终 BA 前，会重新搜索发生变化的整条轨迹。最终 BA 后只做严格过滤和一致性检查。

## 影像注销

`--weak-image-recovery`：

- `off`：不注销。`prebuilt` 的默认值。
- `colmap`：注册达到 20 张影像后，注销没有三维点的影像。`incremental` 的默认值。
- `weak`：在上述条件之外，若影像观测数少于 PnP 最少内点数，或不足注册时的一半，注销并立即尝试重新定位。

初始像对的两张影像不注销，每张影像最多注销两次。

## 可复现实验参数

| 参数 | 作用 |
|---|---|
| `--initial-pair i,j` | 只尝试有序初始像对，失败时结束 |
| `--initial-poses FILE` | 读取共享初始位姿，包含 `image0`、`image1`、行主序 `R1` 和相机中心 `C1` |
| `--estimate-direct-initial-poses FILE` | 用直接匹配估计 `--initial-pair` 的位姿，保存后退出 |
| `--save-initial-poses FILE` | 保存本次重建的初始位姿 |
| `--random-seed N` | 设置相对位姿、PnP 和三角化采样的随机种子 |
| `--pose-snapshots FILE` | 每次注册和每次全局 BA 后写入 JSON Lines 位姿快照，默认关闭 |
| `--track-mode-config FILE` | 设置按需模式参数 |

指定上述任一模式或实验参数时，输出目录会写入 `run_config.json`，记录参数、代码版本、影像顺序、内参和输入文件的 SHA-256。最终轨迹文件继续使用现有 schema，并增加可选的模式元数据。固定随机种子不能消除并行 BA 等步骤带来的全部差异。

## 按需模式配置

| 字段 | 默认值 | 含义 |
|---|---:|---|
| `create_max_angle_deg` | 2.0 | 创建三维点的最大角度误差 |
| `continue_max_angle_deg` | 2.0 | 延续已有三维点的最大角度误差 |
| `create_max_reproj_px`、`continue_max_reproj_px` | 0 | 大于 0 时，用像素阈值替代对应的角度阈值 |
| `complete_max_reproj_px` | 4.0 | 补全的最大像素误差 |
| `merge_max_reproj_px` | 4.0 | 合并的最大像素误差 |
| `retriangulate_max_angle_deg` | 5.0 | 重三角化时延续三维点的最大角度误差 |
| `min_tri_angle_deg`、`max_tri_angle_deg` | 1.5、120.0 | 三角化角范围；注册停滞时最小角降为 0.5° |
| `complete_max_transitivity` | 5 | 补全搜索层数 |
| `max_completion_edges` | 20000 | 每个三维点每次补全访问的最大边数 |
| `ransac_max_pair_samples` | 64 | 鲁棒三角化的最大采样对数 |
| `pnp` | `multiple` | `multiple` 使用全部对应；`voted` 每个特征投票选择一个三维点 |
| `cache_mb` | 512 | 匹配图缓存上限。按需模式以只读方式映射匹配图，直接读取单个特征的匹配边，并限制常驻映射页；映射不可用时使用分块缓存 |

两种模式在 TUM-VI room1 和 room2 上的对比见 [开发日记](../journal/2026-12-27-fisheye-dual-track-modes.md)。

## 最终重新注册与高精度优化

全鱼眼预建轨迹项目可以在增量重建结束后启用 `--final-reregistration on` 和 `--high-precision-refinement on`。两个开关默认关闭。低置信度影像按当前位姿与重新求解 PnP 的一致性判断，观测数量变化作为辅助条件。详见 [鱼眼最终重新注册与高精度优化](fisheye-final-refinement.md) 和 [完整实验报告](../report/fisheye-room2/fisheye-final-refinement-experiments.md)。
