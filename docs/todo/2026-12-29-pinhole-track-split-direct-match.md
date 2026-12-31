# 针孔默认使用 track 拆分和直接匹配

状态：确定的做法  
提出日期：2026-12-29

## 需求

默认针孔和鱼眼使用同一套建轨与注册方式，不需要用户加开关。

## 做法

- 建轨使用分层并查集并写出分量标签，增量重建按与鱼眼相同的规则做 track 拆分。
- 下一张选图和试验 PnP 使用已验证的直接匹配。第一次 PnP 内点不足时，用试验位姿临时三角化，再按原门槛重试。
- 特征数量、阈值和 `image-max-dim` 不变，仍是 15000 / 0.0067 / 3200。

实现和验收结果见 [ETH3D office 诊断与修复报告](../report/eth3d-office-registration/eth3d-office-registration.md)第 12 节，过程见[开发日记](../journal/2026-12-29-eth3d-office-registration.md)。

## 演进

- 2026-12-29：定为默认做法。代码在 [PR #27](https://github.com/huluoboge/InsightAT/pull/27)。
- 2026-12-31：随 `feature/pinhole` 合入 `main`（[PR #51](https://github.com/huluoboge/InsightAT/pull/51)）。
