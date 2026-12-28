# ETH3D office 默认针孔注册修复

日期：2026-12-29。完整诊断、修复和第一手结果见[技术报告](../report/eth3d-office-registration/eth3d-office-registration.md)。

`origin/main` `877d279` 的默认 `isat_sfm` 在 recon 和 5090 上对同一套 WAI office 都只注册 7/26。5090 对照已经完成：压缩包 SHA256 `52ec3a0fea0c0635b730d260879547bfb98bfaf17e8d925e669758dcf83dfdeb`，26 张校验通过；COLMAP 对原始 DSLR 注册 26/26、4443 点、17.71 s，对 WAI 注册 26/26、6383 点、18.01 s；InsightAT `877d279` 默认流程对同一套 WAI 注册 7/26、773 点、8.63 s。注册文件与 recon 相同，均为 `DSC_0230`、`DSC_0236`、`DSC_0237`、`DSC_0238`、`DSC_0239`、`DSC_0240`、`DSC_0241`。

修复在独立 worktree 中完成，基线是 `877d279`。`add-images` 改为按文件名编号。图像数不超过 60 时，seed-eval 评估到全部影像，并用剩余可扩展影像数打破短窗口点数平局。默认针孔下一张图优先选择还能扩展的候选。注册未满时，流水线改试其余 seed 策略。鱼眼选图规则没有改。

## 对照

| 运行 | 输入 | 注册 | 点数 | 墙钟 |
|---|---|---:|---:|---:|
| COLMAP，5090 | 原始 DSLR office | 26/26 | 4443 | 17.71 s |
| COLMAP，5090 | WAI office | 26/26 | 6383 | 18.01 s |
| InsightAT `877d279`，5090 | WAI office | 7/26 | 773 | 8.63 s |
| InsightAT `877d279`，recon | WAI office | 7/26 | 1197 | 29.54 s |
| 修复后默认 `isat_sfm`，recon | WAI office | **26/26** | 8786 | 74.08 s |

修复后 office 的 `images_all.json` 按文件名排序。seed-eval 四种策略都注册 26/26，选中 `balanced`。完整增量注册 26/26，没有触发 seed 重试。

## 回归

| 场景 | `877d279` | 修复后 |
|---|---|---|
| TUM RGB-D `fr1_xyz` 前 120 帧 | 120/120，4789 点，97.23 s | 120/120，4732 点，147.50 s |
| TUM-VI room1 鱼眼 120 | 120/120，4933 点，45.04 s | 120/120，6646 点，48.06 s |

两条回归场景都保持全部注册。TUM 点数接近上次。鱼眼这次后处理被接受，点数高于上次最终优化回滚后的结果。CTest 44/44 通过。
