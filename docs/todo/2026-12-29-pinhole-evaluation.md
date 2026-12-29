# 在 `feature/pinhole` 上评测针孔，稳定后合并到 `main`

状态：确定的做法  
提出日期：2026-12-29

## 需求

针孔改动先在长期特性分支 `feature/pinhole` 上做针对性评测，确认稳定后再进入 `main`。

## 做法

- 针孔的评测和后续修改都进 `feature/pinhole`，不直接进 `main`。
- 评测场景和通过标准在开始前补到本文。
- 评测稳定后，再把 `feature/pinhole` 合并到 `main`。

阶段 0 和阶段 1B（5090 WAI office A–F 特征预算对照）已完成，记录见[针对性评测报告](../report/pinhole-targeted-evaluation/README.md)。阶段 1A 的 recon 同机 `main` / `feature/pinhole` 对照，以及其余代表场景和后续扩展仍待执行。待评测的默认行为见[针孔默认使用 track 拆分和直接匹配](2026-12-29-pinhole-track-split-direct-match.md)，代码在 [PR #27](https://github.com/huluoboge/InsightAT/pull/27)。

## 演进

- 2026-12-29：定下先评测、稳定后再合并的做法，未开始。
- 2026-12-29：完成阶段 0 和 1B；仅完成 5090 上 WAI office 特征预算对照，其他场景和阶段 1A 仍未完成。
