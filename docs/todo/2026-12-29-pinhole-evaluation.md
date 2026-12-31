# 针孔评测已进入 `main`

状态：确定的做法  
提出日期：2026-12-29

## 需求

针孔改动先在长期特性分支 `feature/pinhole` 上做针对性评测，确认稳定后再进入 `main`。

## 做法

- 针孔的评测和后续修改都进 `feature/pinhole`，不直接进 `main`。
- 评测场景和通过标准在开始前补到本文。
- 评测稳定后，再把 `feature/pinhole` 合并到 `main`。

进度：第三批已在 PR #37 合并后的 `feature/pinhole` SHA
`89fb31ef03fc309cff9bab7780ae42b0fcde09d8` 完成两机评测。recon 扩展至 11 个新增
ETH3D 场景并追加 `delivery_area` 两次重复；5090 完成 HEIG-VD Yverdon 航拍、DTU
scan1/scan6 默认与固定内参对照、Stereo vault 初始化失败诊断及旧航拍 pilot 高程
形变跟进分析。总结果和轻量原始证据见[第三批双机评测报告](../report/third-batch-evaluation-2026-12-29/README.md)。

本主题仍未完成：尚未覆盖 ISPRS Dortmund 多相机/UAV+地面航摄、带独立真值的静态鱼眼、
ETH3D 原始畸变图的默认/已知内参同景对照、Yverdon 重复和高程空间模型诊断，以及
完整退化/压力矩阵。航拍数据没有正式内参/畸变标定，不能替代已知标定实验；Stereo
vault 尚未越过初始化阶段。ETH3D 位姿结果是对外部 SfM 参考的对齐误差，不是独立
测量 GT。评测记录已随 `feature/pinhole` 合入 `main`（[PR #51](https://github.com/huluoboge/InsightAT/pull/51)）；尚未覆盖的场景仍保留在上文。
相关默认行为方案见[针孔默认使用 track 拆分和直接匹配](2026-12-29-pinhole-track-split-direct-match.md)，
代码由 [PR #27](https://github.com/huluoboge/InsightAT/pull/27) 引入，现已在 `main`。

## 演进

- 2026-12-29：完成第三批双机评测和证据归档；扩展场景、标定条件、鱼眼及退化压力覆盖仍未齐全，是否合并另行决定。
- 2026-12-31：`feature/pinhole` 已合入 `main`。未覆盖场景继续留在本主题，不把本次合入写成评测矩阵已全部完成。
