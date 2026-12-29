# 在 `feature/pinhole` 上评测针孔，稳定后合并到 `main`

状态：确定的做法  
提出日期：2026-12-29

## 需求

针孔改动先在长期特性分支 `feature/pinhole` 上做针对性评测，确认稳定后再进入 `main`。

## 做法

- 针孔的评测和后续修改都进 `feature/pinhole`，不直接进 `main`。
- 评测场景和通过标准在开始前补到本文。
- 评测稳定后，再把 `feature/pinhole` 合并到 `main`。

进度：针对性评测已启动，第二批已在 PR #36 合并后的 `feature/pinhole` SHA
`c7bca9551874232a951e2cb53ea6622351e4e3fe` 完成 ETH3D `delivery_area`（44/44）、
`terrains`（42/42，三次运行）及 HEIG-VD 32 图航拍 pilot（32/32）。汇总、误差口径和
证据见[第二批整体评测报告](../report/second-batch-evaluation-2026-12-29/README.md)
与[ETH3D 分项报告](../report/eth3d-second-batch-2026-12-29/README.md)。

本主题仍未完成：第二批方案不是全覆盖矩阵。更多 ETH3D 场景（包括 meadow、
terrace、relief 等候选）、ISPRS Dortmund 多相机/UAV+地面数据、正式标定对照、
带独立真值的静态鱼眼、航拍代表场景重复运行以及完整退化/压力范围仍待后续筛选和
执行。此次航拍数据没有正式内参/畸变标定，只能作为自标定/近似初值测试。本文状态
不表示已经确认合并到 `main`；依约仍在 `feature/pinhole` 上评测，合并决定另行处理。
相关默认行为方案见[针孔默认使用 track 拆分和直接匹配](2026-12-29-pinhole-track-split-direct-match.md)，
代码由 [PR #27](https://github.com/huluoboge/InsightAT/pull/27) 引入。

## 演进

- 2026-12-29：定下先评测、稳定后再合并的做法；第二批目标 SHA 的两个 ETH3D 场景和一个受限航拍 pilot 已完成，完整数据矩阵与是否合并仍待处理。
