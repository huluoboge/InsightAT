# TODO

每个主题一份文档，文件名用 `YYYY-MM-DD-topic.md`，日期是提出日期；本页只做索引。想法定下来后，文件不移动、不改名，只改状态、在“演进”里追加一行，并把索引条目换到“确定的做法”。做完的在索引里打勾，放弃的写一句原因，都不删除。

尚未实现的能力和边界见 [`design/roadmap.md`](../design/roadmap.md)，这里不重复列。

## 想法

- 2026-12-30 [Rig 多相机重建](2026-12-30-rig.md)，复用现有项目导入、短基线起图、尺度恢复与时序估计。

- 2026-12-30 [视频重建的鲁棒性、精度和速度计划](2026-12-30-video-quality.md)，基于 #40 的实测结果，验收指标待确认。

- 2026-12-29 [按场景稀密自动选择特征数量](2026-12-29-pinhole-feature-budget.md)：方案已写，尚未实测和实现，还没有确认采用。

## 确定的做法

- [x] 2026-12-29 [针孔默认使用 track 拆分和直接匹配](2026-12-29-pinhole-track-split-direct-match.md)：代码由 [PR #27](https://github.com/huluoboge/InsightAT/pull/27) 引入，已随 `feature/pinhole` 合入 `main`（[PR #51](https://github.com/huluoboge/InsightAT/pull/51)）。
- [ ] 2026-12-29 [针孔评测已进入 `main`](2026-12-29-pinhole-evaluation.md)：第三批双机评测已完成并归档；ISPRS 多相机/UAV+地面、静态鱼眼、ETH3D 原图畸变对照、Yverdon 重复和完整退化矩阵仍未覆盖。
- [ ] 2026-12-29 [InsightAT 视频支持分阶段实施计划](2026-12-29-video-support.md)：[真实序列已跑通逐帧定位](../report/video-flow/README.md)，按最新要求复用历史基线。`feature/video` 已由 [PR #50](https://github.com/huluoboge/InsightAT/pull/50) 合入 `main`。
- [ ] 2026-12-31 [SfM 版本评测记录](2026-12-31-sfm-evaluation-records.md)：每次版本升级按同一数据集清单和指标口径重跑，追加新行并保留旧版本行。
