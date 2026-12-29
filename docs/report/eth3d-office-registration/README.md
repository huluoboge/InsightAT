# ETH3D office 默认针孔注册修复

| 日期 | 文档 | 内容 |
|---|---|---|
| 2026-12-29 | [诊断与修复报告](eth3d-office-registration.md) | WAI office 7/26 的原因、修复、5090 对照、旧顺序重放、track 连接、提高特征数对照，以及修复后的第一手结果 |
| 2026-12-29 | [开发日记](../../journal/2026-12-29-eth3d-office-registration.md) | 耗时拆分、点数和注册数对照 |
| 2026-12-29 | [WAI office 特征预算评测](../pinhole-targeted-evaluation/README.md) | 固定 `feature/pinhole` 提交的 A–F 单因素对照，含 26 张总特征数与 A 组 runner 退出码调查 |

## 使用方法

默认针孔流程不用新开关：

```bash
isat_sfm -i /path/to/images -w work/
```

影像按文件名编号。图像数不超过 60 时，seed-eval 会评估到全部影像。默认针孔选图会优先还能继续扩展的候选。完整注册失败时，流水线会改用其余 seed 策略重试增量重建。鱼眼和已知内参路径保持原来的选图规则。
