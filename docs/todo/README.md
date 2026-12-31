# TODO

每个主题一份文档，文件名用 `YYYY-MM-DD-topic.md`，日期是提出日期；本页只做索引。想法定下来后，文件不移动、不改名，只改状态、在“演进”里追加一行，并把索引条目换到“确定的做法”。做完的在索引里打勾，放弃的写一句原因，都不删除。

尚未实现的能力和边界见 [`design/roadmap.md`](../design/roadmap.md)，这里不重复列。

## 想法

- 2026-12-29 [按场景稀密自动选择特征数量](2026-12-29-pinhole-feature-budget.md)：方案已写，尚未实测和实现，还没有确认采用。

## 确定的做法

- [ ] 2026-12-29 [针孔默认使用 track 拆分和直接匹配](2026-12-29-pinhole-track-split-direct-match.md)：代码在 [PR #27](https://github.com/huluoboge/InsightAT/pull/27)，尚未合并。
- [ ] 2026-12-29 [在 `feature/pinhole` 上评测针孔，稳定后合并到 `main`](2026-12-29-pinhole-evaluation.md)：第三批双机评测已完成并归档；ISPRS 多相机/UAV+地面、静态鱼眼、ETH3D 原图畸变对照、Yverdon 重复和完整退化矩阵仍未覆盖。
- [ ] 2026-12-31 [SfM 版本评测记录](2026-12-31-sfm-evaluation-records.md)：每次版本升级按同一数据集清单和指标口径重跑，追加新行并保留旧版本行。
