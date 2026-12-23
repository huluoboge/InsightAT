# 2026-12-23 剩余设计稿分类整理

## 目标

把归档里剩下的设计思考按现行规则分流：仍成立的内容进入现行设计，过时或混合旧稿进入日记，尚未实现的方向留在路线图。

## 当时的问题

- [`docs/design/`](../design/README.md) 已经按当前代码重写，但 IDC blob、CLI 日志、数据模型边界、序列化、坐标系和编码约定仍主要写在旧设计稿里。
- 旧稿混有后来已经变化的事实，例如匹配 blob 仍写成 `matches` / `match_scores`，BA 仍写成只走 CPU Ceres，源码树仍包含 Qt 目录。
- 更早被放弃的并行混合 SfM、Qt 界面、CRS 中心设计和产品总览，继续留在归档里，和日记体系脱节。

## 决定

1. 仍与当前代码一致的设计细节，按代码核对后写入 `docs/design/`。
2. 与当前实现不一致、或已被取代的设计思考，按日期收入日记，并加历史说明。
3. 仍计划但未实现的能力写入 [`docs/design/roadmap.md`](../design/roadmap.md)。
4. 混合旧稿中仍成立的部分吸收进现行设计，原文整篇作为日记保留。
5. 收入日记后，删除归档中的对应设计稿。使用指南、旋转参考卡片、早期报告和用户说明继续留在归档。

## 吸收进现行设计的内容

- IDC 容器与当前 blob 契约，含 geopack
- CLI 的 stdout / stderr、`ISAT_EVENT`、日志级别和运行日志目录
- 项目模型与求解输入的边界
- Cereal / JSON / IDC 的序列化分工
- 局部坐标系、四元数位姿和 BA 内参模型
- 当前源码布局、依赖边界和编码约定

## 收入日记的原文

| 日期 | 日记 | 原路径 |
|------|------|--------|
| 2026-04-25 | 旧正式设计稿与更早放弃的设计 | `docs/archive/2026-09-28/develop/design/`、`docs/archive/2026-09-28/archive/design/` |
| 2026-05-16 | IDC 旧规格 | `docs/archive/2026-09-28/develop/design/13_idc_format_spec.md` |
| 2026-09-28 | 当时的未实现项清单 | `docs/archive/2026-09-28/develop/design/14_roadmap.md` |

## 验证

- 现行设计中的 blob 名、日志目录、geopack 默认输出和源码布局与当前代码一致。
- 日记能打开各篇旧设计稿，归档中不再保留这些原文。
- 日记和归档入口中的旧设计路径已改到日记或现行设计。

## 结果

现行设计入口见 [`docs/design/README.md`](../design/README.md)。旧设计稿见 [`docs/journal/README.md`](README.md)。
