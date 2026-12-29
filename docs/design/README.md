# InsightAT 现行设计

本目录主要描述**当前代码实际采用的设计**。它随实现一起维护：代码变了，这里就要改。

[fisheye.md](fisheye.md) 是例外：它是可修订的鱼眼架构与落地计划，文首标明“计划，供持续修订”。不要把它读成已经实现的能力。[pinhole-feature-budget.md](pinhole-feature-budget.md) 也是例外：它是尚未实测和实现的方案。现行多模型缺口写在 [sfm.md](sfm.md)、[pipeline.md](pipeline.md)、[data.md](data.md) 和 [roadmap.md](roadmap.md)。

| 文档 | 内容 |
|------|------|
| [overview.md](overview.md) | 目标、分层、当前边界 |
| [pipeline.md](pipeline.md) | 端到端流水线、CLI、工作目录 |
| [pipeline-strategies.md](pipeline-strategies.md) | 默认与已知内参重建策略、相机输入、后处理和结果清单 |
| [data.md](data.md) | 项目、任务快照、IDC、身份契约 |
| [sfm.md](sfm.md) | 增量 SfM、Track、内参、BA |
| [fisheye-track-modes.md](fisheye-track-modes.md) | 鱼眼预建轨迹与按需三角化模式 |
| [fisheye-final-refinement.md](fisheye-final-refinement.md) | 鱼眼最终重新注册与高精度优化 |
| [fisheye.md](fisheye.md) | 鱼眼完整支持的架构评估与落地计划。用户初值鱼眼已由 T13 验收；自标定和 CUDA 鱼眼 geo 仍后移或未做 |
| [fisheye-tasks/README.md](fisheye-tasks/README.md) | 鱼眼计划拆成的可执行任务。T01–T07、T09–T13 已完成；T08 自标定后移 |
| [runtime.md](runtime.md) | 计算后端、构建、打包、界面 |
| [release.md](release.md) | 版本对齐、预发布和 GitHub Release 步骤 |
| [conventions.md](conventions.md) | 源码布局、依赖边界、命名与日志约定 |
| [agent.md](agent.md) | Agent 发现、查询、事件和验收约定 |
| [pinhole-feature-budget.md](pinhole-feature-budget.md) | 按场景稀密自动选择针孔特征数量的方案，尚未实测和实现 |
| [roadmap.md](roadmap.md) | 明确尚未实现的能力 |
| [ba-snapshot.md](ba-snapshot.md) | BA 快照格式 |
| [idea.md](idea.md) | 系统设计初衷与取舍，作为现行设计的背景材料 |

相关文档：

- 成体系技术报告：[`../report/report.md`](../report/report.md)
- 技术报告索引：[`../report/README.md`](../report/README.md)
- 2026-12-27 鱼眼重建技术报告：[`../report/fisheye-2026-12-27/README.md`](../report/fisheye-2026-12-27/README.md)
- 现状看板：[`../TECHNICAL_STATUS.md`](../TECHNICAL_STATUS.md)
- 开发日记：[`../journal/`](../journal/README.md)

模块内部实现细节仍可写在源码旁，例如 `src/algorithm/modules/matching/DESIGN.md`。那些文件从属于本目录描述的现行设计；若冲突，以代码和本目录为准。
