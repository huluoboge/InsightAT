# ETH3D office 默认针孔注册：诊断与修复

日期：2026-12-29（Asia/Shanghai）  
机器：recon，Ubuntu 22.04.5 LTS，20 核，NVIDIA GeForce RTX 3090，驱动 595.84  
基线提交：`origin/main` `877d279`  
修复分支：`cursor/office-registration-robustness-acea`  
输入：recon 上同一套 WAI office，`/home/recon/data/00scene/sfm/eth3d/raw/office/images`，26 张。扩展名 `.png`，内容是 JPEG，6221×4146，无相机 EXIF。

对照数字采用 5090 已完成的同一套 WAI 复跑，不另开数据来源讨论。压缩包 SHA256 `52ec3a0fea0c0635b730d260879547bfb98bfaf17e8d925e669758dcf83dfdeb`，26 张校验通过。

## 结论

`877d279` 的默认 `isat_sfm` 在这套 WAI office 上只注册 7/26。5090 上 COLMAP 默认稀疏重建对同一套图注册 26/26。修复后，recon 用默认参数注册 **26/26**，8786 点。TUM RGB-D `fr1_xyz` 前 120 帧仍是 120/120；TUM-VI room1 已知内参鱼眼 120 张仍是 120/120。CTest 44/44 通过。

7/26 不是影像损坏，也不是特征提取失败。失败跑的 tracks 完整，卡住的是增量注册：导入顺序不稳定，seed-eval 只看前 6 张的点数，默认针孔下一张图偏向局部重叠，注册停下后不再换 seed。

## 1. 5090 对照

| 程序 | 输入 | 注册 | 点数 | 墙钟 |
|---|---|---:|---:|---:|
| COLMAP 默认稀疏 | 原始 DSLR office | 26/26 | 4443 | 17.71 s |
| COLMAP 默认稀疏 | WAI office | 26/26 | 6383 | 18.01 s |
| InsightAT `877d279` 默认 `isat_sfm` | 同一套 WAI office | 7/26 | 773 | 8.63 s |

5090 上 InsightAT 注册下来的 7 个文件与 recon 失败跑相同：

`DSC_0230`、`DSC_0236`、`DSC_0237`、`DSC_0238`、`DSC_0239`、`DSC_0240`、`DSC_0241`

recon 上 `877d279` 对同一套 WAI 的失败跑是 7/26、1197 点、29.54 s。两边都停在同一组 7 张。COLMAP 在同一套 WAI 图上注册满 26 张，说明这套图可以重建。

## 2. 失败原因

### 2.1 导入顺序不稳定

`isat_project add-images` 按目录遍历顺序编号。同一批图在不同机器上可以得到不同的 `image_index`。初始对、seed 窗口和后续选图都依赖这个顺序。recon 失败跑的 `images_all.json` 第一张是 `DSC_0228.png`；5090 失败跑的第一张是 `DSC_0229.png`。

### 2.2 seed-eval 只看短窗口点数

默认 `--max-eval-images 6`。旧分数是 `100 * registered + 5 * log1p(points)`。recon 失败跑里，`balanced`、`wide_baseline`、`conservative` 都停在 `DSC_0236`–`DSC_0241`，6 张、1814 点。`support_first` 注册了另一组 6 张，只有 1445 点，因此落选。完整重建沿用点数更多的局部团，再注册 `DSC_0230` 后停在 7/26。此时 `DSC_0220` 只有 25 个 resection 内点，`DSC_0229` 只有 21 个，门槛是 30。

同一套 tracks 改用 `support_first` 后，完整增量可以注册 26/26。用户此前成功跑选中的也是 `support_first`。

### 2.3 默认针孔选图不看后续能否扩展

默认针孔用 `choose_resection_candidates()` 统计已三角化 3D-2D 和覆盖率。鱼眼路径用直接匹配支持，这次没有改那条路径。对已经长死的局部团，只把鱼眼选图接到同一初始对上，仍然停在 7/26。

### 2.4 注册停下后不再换 seed

完整增量一旦连续没有合格候选就结束。即使另一个 seed 策略能长满，流水线也不会重试。

## 3. 修复

1. `add-images` 先收集文件，再按文件名排序；递归导入按规范化相对路径排序。同一目录每次得到同一套 `image_index`。
2. seed-eval 分数改为 `100 * registered + 10 * remaining_expandable + 5 * log1p(points)`。`remaining_expandable` 是尚未注册、且已有足够 3D-2D 的影像数。图像数不超过 60 时，评估窗口提升到全部影像，避免短窗口把死胡同 seed 判成胜者。
3. 默认针孔选图在覆盖率合格之后，优先选择与其余未注册影像共享 track 更多的候选。试验 PnP 也优先可扩展候选。鱼眼 chooser 的 `expansion` 保持 0，排序不变。
4. 默认针孔在连续失败后做一次 last-chance 扩展重排。完整增量若注册数小于输入影像数，`isat_sfm` 按 seed-eval 排名重试其余策略，保留注册数更多、点数更多的结果。

鱼眼直接匹配选图、已知内参鱼眼流程和 resection 门槛 30 都没有改。

## 4. 修复后结果

命令都使用独立构建目录中的绝对路径 `isat_sfm`，默认参数。office 与 TUM 不加 `--camera`。鱼眼使用与 2026-12-29 Linux 验证相同的 120 张 8-bit 子集和 `cameras.json`。

工作根目录：`/home/recon/Git/04jones/insightat-branches/office-robustness-20261229`

| 场景 | 输入 | 注册 | 点数 | 墙钟 | 流水线 |
|---|---|---:|---:|---:|---:|
| WAI office | 26 张 WAI 图 | **26/26** | 8786 | 74.08 s | 73.925 s |
| TUM RGB-D `fr1_xyz` 前 120 帧 | 连续 120 张 | 120/120 | 4732 | 147.50 s | 147.358 s |
| TUM-VI room1 鱼眼 120 | 已知内参 | 120/120 | 6646 | 48.06 s | 47.869 s |

### 4.1 WAI office

| 项目 | 值 |
|---|---|
| 开始 / 结束 | 2026-12-29 02:19:49 / 02:21:03（Asia/Shanghai） |
| 退出码 | 0 |
| 策略 / 几何后端 | `default` / `default` |
| `images_all.json` 顺序 | 文件名排序，第一张 `DSC_0219.png`，最后一张 `DSC_0255.png` |
| tracks | 11637 |
| seed-eval | 注册窗口 26。四种策略都是 26/26、8887 点。选中 `balanced` |
| 初始对 | `(20, 19)`，即 `DSC_0250` / `DSC_0249` |
| 最终注册 | 26 / 26 |
| 点数 | 8786 |
| 最终焦距 | `fx=3432.48` |
| seed 重试 | 没有触发，第一次完整增量已经 26/26 |
| 工作目录 | `runs/pinhole-eth3d-office` |

阶段耗时：extract 11.7 s + 1.4 s，match 1.2 s，seed-eval 38.8 s，incremental-sfm 19.9 s。小场景把 seed-eval 扩到全量注册，所以总时间高于失败跑的 29.54 s。

### 4.2 回归

2026-12-29 在 `877d279` 上，TUM 120 是 120/120、4789 点、97.23 s；鱼眼 120 是 120/120、4933 点、45.04 s。修复后两者仍全部注册。TUM 点数 4732，与上次接近。鱼眼这次后处理被接受，点数 6646；上次最终优化回滚后是 4933 点。两次都保持 120/120 和固定鱼眼内参。

TUM 图像数 120，大于 60，seed-eval 仍用 6 张窗口。选中 `balanced`，窗口内 6 张、756 点、`remaining_expandable_images=114`。鱼眼选中 `support_first`。两条路径都没有触发 seed 重试。

TUM 墙钟从 97.23 s 升到 147.50 s。seed-eval 69.4 s，incremental-sfm 49.6 s。默认针孔选图增加了剩余影像的 track 交集统计，这是这次耗时上升的主要来源。注册数没有回退。

## 5. 测试

```bash
ctest --test-dir /home/recon/Git/04jones/insightat-branches/office-robustness-20261229/build --output-on-failure
```

2026-12-29 02:17:49 到 02:19:18（Asia/Shanghai），100% tests passed, 0 tests failed out of 44，墙钟 89.33 s。新增 `SeedEvalCommonTests` 覆盖可扩展分数和小场景评估窗口；`add_images_stable_order` 检查导入后按 `a.png`、`b.png`、`c.png` 编号；`ResectionCandidateCacheTests` 检查默认针孔优先可扩展候选。

## 6. 限制

- 这次没有在 recon 上重跑 COLMAP，也没有重跑原始 DSLR。COLMAP 数字沿用 5090 对照。
- 图像数大于 60 时，seed-eval 仍用短窗口，但分数会计入 `remaining_expandable`。
- 默认针孔选图更偏向能继续生长的影像，大场景耗时会增加。
- 没有评估 ETH3D 其余场景，也没有跑 TUM 全长 798 张。
