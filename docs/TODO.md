# TODO

这里只记还没定的想法和已经决定要做的事，每条一两行，细节放在链接的文档里。想法定下来后移到“确定的做法”，并保留提出日期和确定日期；做完打勾，附结果文档或 PR；放弃的写一句原因，不删除。

尚未实现的能力和边界见 [`design/roadmap.md`](design/roadmap.md)，这里不重复列。

## 想法

- 2026-12-29 提出：按场景稀密自动选择特征数量。还没有确认采用。方案见 [`design/pinhole-feature-budget.md`](design/pinhole-feature-budget.md)。

## 确定的做法

- [ ] 2026-12-29 提出并确定：针孔默认使用 track 拆分和直接匹配，与鱼眼一致。代码在 [PR #27](https://github.com/huluoboge/InsightAT/pull/27)，尚未合并。结果见 [office 报告第 12 节](report/eth3d-office-registration/eth3d-office-registration.md)。
- [ ] 2026-12-29 提出并确定：在 `feature/pinhole` 上做针对性的针孔评测，稳定后再合并到 `main`。未开始。
