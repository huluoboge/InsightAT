# ETH3D office 默认针孔注册：诊断与修复

日期：2026-12-29（Asia/Shanghai）  
机器：recon，Ubuntu 22.04.5 LTS，20 核，NVIDIA GeForce RTX 3090，驱动 595.84  
基线提交：`origin/main` `877d279`  
修复分支：`cursor/office-registration-robustness-acea`  
输入：recon 上同一套 WAI office，`/home/recon/data/00scene/sfm/eth3d/raw/office/images`，26 张。扩展名 `.png`，内容是 JPEG，6221×4146，无相机 EXIF。

对照数字采用 5090 已完成的同一套 WAI 复跑，不另开数据来源讨论。压缩包 SHA256 `52ec3a0fea0c0635b730d260879547bfb98bfaf17e8d925e669758dcf83dfdeb`，26 张校验通过。

## 结论

`877d279` 的默认 `isat_sfm` 在这套 WAI office 上只注册 7/26。5090 上 COLMAP 默认稀疏重建对同一套图注册 26/26。修复后，recon 按文件名排序的默认跑注册 **26/26**，8786 点。把 `images_all.json` 复现成 recon 失败跑的未排序顺序后，默认增量仍然注册 **26/26**，7799 点；这次 seed-eval 里 `balanced` 仍停在 7 张，胜出的是注册满 26 张的 `support_first`。TUM RGB-D `fr1_xyz` 前 120 帧仍是 120/120；TUM-VI room1 已知内参鱼眼 120 张仍是 120/120。CTest 44/44 通过。

未修复的 `877d279` 只把匹配特征上限从 15000 改到 40000 后，这套图实际提出的特征数没有增加，匹配 tracks 也与 15000 跑相同。当天默认导入顺序已经是文件名排序，这一跑注册 26/26、8929 点；同一天默认 15000 对照也是 26/26、8929 点。复现失败跑未排序顺序后，40000 仍注册 7/26，seed-eval 仍选 `balanced`，`balanced` 仍停在 7 张。40000 没有改成默认值。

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

导入改为按文件名编号。seed-eval 先看注册数，再看还能继续扩展的未注册影像，图像数不超过 60 时评估到全部影像。默认针孔下一张图在覆盖率合格后优先选择还能扩展的候选。注册未满时，流水线改试其余 seed 策略；默认针孔连续失败时还会再做一次扩展重排。鱼眼直接匹配选图、已知内参鱼眼流程和 resection 门槛 30 都没有改。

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

阶段耗时：extract 11.7 s + 1.4 s，match 1.2 s，seed-eval 38.8 s，incremental-sfm 19.9 s。小场景把 seed-eval 扩到全量注册，所以总时间高于失败跑。

### 4.2 复现 recon 失败跑的未排序顺序

文件名排序后的 26/26 还不能单独说明旧失败顺序已经修好。本次用 recon `877d279` 失败跑的 `images_all.json` 顺序重放：

`DSC_0228`，`DSC_0250`，`DSC_0222`，`DSC_0238`，`DSC_0237`，`DSC_0254`，`DSC_0229`，`DSC_0252`，`DSC_0242`，`DSC_0219`，`DSC_0251`，`DSC_0241`，`DSC_0239`，`DSC_0236`，`DSC_0255`，`DSC_0243`，`DSC_0231`，`DSC_0223`，`DSC_0248`，`DSC_0220`，`DSC_0235`，`DSC_0240`，`DSC_0230`，`DSC_0249`，`DSC_0253`，`DSC_0221`

修复后的 `add-images` 会按文件名排序，因此这次先按上述顺序逐张导入，确认 `images_all.json` 与失败跑一致，再以默认参数跑 extract 之后的阶段。影像仍是同一套 WAI office 原文件。

| 项目 | 值 |
|---|---|
| 开始 / 结束 | 2026-12-29 02:28:06 / 02:28:44（Asia/Shanghai） |
| 含按序导入的墙钟 | 37.33 s |
| `isat_sfm --existing-task` 墙钟 | 36.02 s |
| 流水线 | 35.900 s |
| tracks | 11577，与 recon 失败跑相同 |
| seed-eval | 窗口 26。`support_first` 注册 26/26、7365 点，排名第一。`balanced`、`wide_baseline`、`conservative` 都停在 7 张、2156 点 |
| 初始对 | `(10, 8)`，即 `DSC_0251` / `DSC_0242` |
| 最终注册 | **26 / 26** |
| 点数 | 7799 |
| seed 重试 | 没有触发。完整增量第一次就用胜出的 `support_first` 注册满 26 张 |
| 工作目录 | `runs/pinhole-eth3d-office-recon-failed-order` |

这条旧顺序上，短窗口失败形态还在：`balanced` 仍然只能长到 7 张。修复后它不再当选，因为全量 seed-eval 让 `support_first` 注册到 26 张，分数先看注册数。排序本身不是这条旧顺序 26/26 的原因。

### 4.3 耗时拆分：74.08 s 对 8.63 s

5090 上 `877d279` 失败跑只公布了墙钟 8.63 s、流水线 8.531 s，没有阶段耗时。同机对照用 recon 上同一次 `877d279` 失败跑：墙钟 29.54 s，流水线 29.423 s。

修复后按文件名排序的 74.08 s 墙钟、73.925 s 流水线拆分如下。匹配含 match、geo 和 focal-from-geo。其他含 create 各步和 tracks。

| 阶段 | `877d279` recon 失败跑 | 修复后排序跑 | 修复后旧顺序跑 |
|---|---:|---:|---:|
| 特征提取 | 19.059 s | 13.095 s | 8.016 s |
| 匹配 | 1.647 s | 1.722 s | 1.506 s |
| seed-eval | 3.947 s | 38.833 s | 14.570 s |
| 增量重建 | 1.655 s | 19.873 s | 11.741 s |
| 其他 | 3.102 s | 0.394 s | 0.063 s |
| 流水线合计 | 29.423 s | 73.925 s | 35.900 s |
| 墙钟 | 29.54 s | 74.08 s | 36.02 s |

74.08 s 相对 8.63 s，首先不是同一台机器：recon 上未修复的失败跑已经是 29.54 s。同机从 29.54 s 升到 74.08 s，主要不是特征或匹配。seed-eval 从 3.947 s 升到 38.833 s，因为 26 张图现在对四种策略都做到全部注册，排序跑里四种策略各自都跑满 26 张。增量重建从 1.655 s 升到 19.873 s，因为这次注册了 26 张，失败跑只注册 7 张后就停了。两次修复跑都没有触发 seed 重试，所以变慢不是重试造成的。旧顺序跑的 seed-eval 只有 14.570 s，因为三个策略在 7 张就停了，只有 `support_first` 跑满。

### 4.4 回归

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
- 5090 上 `877d279` 失败跑只保留了 8.63 s 总墙钟，没有阶段耗时。阶段对照用 recon 上同一次失败跑。

## 7. 未修复 `877d279`：特征上限 15000 改到 40000

这次不改算法，也不改默认参数。`877d279` 的 `isat_sfm` 把匹配特征写死为 `--nfeatures 15000`，没有命令行开关。实验仍用该提交的构建，默认针孔，其余提取参数保持原样，只在两次 `isat_extract` 里把 `--nfeatures` 换成 40000。检索特征仍是 1500。输入仍是同一套 WAI office。工作目录：`/home/recon/Git/04jones/insightat-branches/office-nfeat40000-877d279-20261229`。

26 张图在 15000 上限下，原始匹配特征最多 13246，NMS 后最多 13097，全部低于 15000。改成 40000 后，这 26 张的原始特征数和 NMS 后特征数与 15000 跑逐张相同。失败顺序上，40000 的 tracks 文件与 recon 上那次 15000 失败跑的 tracks 文件哈希相同，都是 11577 条。

### 7.1 默认导入顺序

2026-12-29 07:18:51 到 07:19:29（Asia/Shanghai）。当天 office 图像目录的默认导入顺序已经是文件名排序：第一张 `DSC_0219.png`，最后一张 `DSC_0255.png`。这和 recon 失败跑的未排序顺序不同。

| 项目 | 40000 | 同日默认 15000 对照 |
|---|---|---|
| 注册 | **26 / 26** | **26 / 26** |
| 点数 | 8929 | 8929 |
| tracks | 11637 | 11637 |
| seed-eval | 选中 `balanced`。窗口仍是 6，四种策略都是 6 张、1425 点 | 选中 `balanced` |
| 初始对 | `(20, 19)`，即 `DSC_0250` / `DSC_0249` | 同左 |
| 墙钟 | 37.50 s | 36.66 s |
| 提取后流水线 | 27.826 s | 36.521 s 含 create 与 extract |
| 工作目录 | `runs/default-order` | `runs/default-order-nfeat15000` |

40000 跑的匹配特征提取 7.385 s，检索特征提取 1.283 s。提取之后：match 1.016 s，geo 0.351 s，focal-from-geo 0.157 s，tracks 0.066 s，seed-eval 6.740 s，incremental-sfm 19.493 s。两次默认顺序跑的 tracks 文件哈希相同。默认顺序上的 26/26 来自当天已经按文件名导入，40000 没有多提出特征。

### 7.2 复现失败跑的未排序顺序

2026-12-29 07:19:29 到 07:19:47（Asia/Shanghai）。按 recon 失败跑的 `images_all.json` 逐张导入，确认顺序一致后，再以 40000 跑提取和后续默认阶段。

| 项目 | 值 |
|---|---|
| 注册 | **7 / 26** |
| 点数 | 1197 |
| tracks | 11577，与 recon 15000 失败跑相同 |
| seed-eval | 选中 `balanced`。`balanced`、`wide_baseline`、`conservative` 都是 6 张、1814 点；`support_first` 是 6 张、1445 点 |
| 最终注册文件 | `DSC_0230`、`DSC_0236`、`DSC_0237`、`DSC_0238`、`DSC_0239`、`DSC_0240`、`DSC_0241` |
| 墙钟 | 17.70 s，含按序导入 |
| 提取后流水线 | 7.457 s |
| 工作目录 | `runs/failed-order` |

完整增量用的就是 `balanced`。它先注册到 6 张，再注册 `DSC_0230`，然后停在 **7** 张。卡住时还剩两个 resection 候选：`DSC_0220` 的最好内点数是 **25**，`DSC_0229` 是 **21**，门槛是 30。两次 BA 重试后，这两个内点数没有变化。`balanced` 在这条未排序顺序上仍然停在 7 张。

40000 没有让未修复的 `877d279` 在旧失败顺序上注册满。默认特征上限仍是 15000。
