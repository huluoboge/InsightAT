# 鱼眼 Track 关联：交接说明

日期：2026-12-25  
分支：`feature/fisheye`  
仓库：`/home/recon/Git/04jones/insightat-branches/feature-fisheye/InsightAT`  
读者：准备继续做 Track 关联实验的 agent

这份说明记录已经核对过的事实、已经放弃的方案，以及下一轮建议尝试的策略。下一轮先做可验证的实验，再决定要不要改 TrackStore 拓扑。

## 1. 要解决的问题

当前增量 SfM 在建 Track 阶段用 Union-Find 把已验证匹配合并成连通分量。一个分量对应一个 Track，一个 Track 只保存一个三维点。同图冲突检测只能发现“同一张影像上出现两个观测”，发现不了下面这种误合并：

- ABC 属于空间点 P1
- DEF 属于空间点 P2
- C-D 是错误匹配
- 六个观测来自不同影像

合并后 Track 为 `{A,B,C,D,E,F}`。稳健三角化可能让 ABC 成为内点、DEF 成为外点。Mask 恢复只能让观测重新支持原来的三维点，不能让同一个 Track 同时表达两个正确三维点。DEF 即使交会条件很好，也可能一直进不了重建，还会在 PnP 里形成错误的 2D-3D 对应。

鱼眼边上，Track 合并目前看 `E_ok` 和 E 内点 mask，不看 `twoview_ok`。`twoview_ok` 表示 E 分解加 bearing 三角化成功，并且至少 50 个两视图点、中位视差至少 2°、中位深度基线比在 `[2, 500]`。纯旋转或近似纯旋转可以通过 E 模型，但过不了 `twoview_ok`。因此：

- 只让 `twoview_ok` 边进入 Track，注册和精度都会变好，但会丢掉本该连上的纯旋转对应。
- `twoview_ok` 适合标记深度可观测性，不适合单独决定 Track 成员。
- 关联可信度和三角化能力必须分开。

产品约束仍然有效：纯透视路径保持不变；鱼眼项目使用可信但不必精确的用户内参；不自动估计内参；已有 BA `--fix-intrinsics` / `--allow-refinement` 开关保持有效。

## 2. 已经定下的取舍

1. 保留现有 Union-Find、SoA、Mask、Dirty Queue、Pose Epoch。
2. 不做“一个 Track 最多 64 个观测”的位图方案。长 Track 是这次数据的主体。
3. 第一版不保存观测邻接矩阵，不维护全局动态连通图，不复制整份 TrackStore，不保留历史父子 Track。
4. 强链接用来实现分层 Union-Find：先合并强匹配，得到强分量；再合并其余已验证匹配，得到候选组。
5. 影像之间的两视图几何关系作为 Track 内观测的可信度先验。它不能代替特征点是否真的匹配过。
6. 一个候选组允许长出多个逻辑 Track。具体策略见第 6 节。
7. 观测被判成 Outlier 时，不要立刻从关联图里删除，也不要立刻 Split。位姿不准时，正确匹配也会暂时成为外点。
8. 透视路径不改。鱼眼相关改动不要回退或改写无关的 extraction 脏文件。

`feature/track-graph` 的提交 `c82555c` 已经做过观测图、Split 和 Merge，但没有完成增量 SfM 集成。它的局部操作和全局结构耦合过重：`capture_graph_mutation_state()` 会复制整份 TrackStore 状态，`rebuild_active_tracks_from_graph()` 会扫描全部 Track，并把旧 child 留成历史对象后再 `add_track()`。那次实验没有证明图方法不适合，只说明那种实现方式太重。不要从那个分支直接接着改。

## 3. 当前工作区

HEAD 是 `21fa8da`。下面这些改动还没有提交。

与本次鱼眼 Track 实验有关、需要保留的未提交改动：

- `src/algorithm/modules/sfm/resection_batch.h`
- `src/algorithm/modules/sfm/resection_batch.cpp`
- `src/algorithm/modules/sfm/resection.h`
- `src/algorithm/modules/sfm/resection.cpp`
- `src/algorithm/modules/sfm/incremental_sfm_pipeline.cpp`
- `src/algorithm/modules/sfm/test_resection_candidate_cache.cpp`
- `src/algorithm/modules/sfm/calibrated_fisheye_geometry_test.cpp`

这些改动做的是影像对级别的近似：鱼眼工程用 View Graph 里的 `twoview_ok` 边，只让“当前 Track 中存在已注册观测，且该观测所在影像与当前影像有 `twoview_ok` 关系”的观测进入下一张影像选择和试验 PnP。透视的 `choose_resection_candidates()` 保持原样。`resection_single_image()` 增加了可选的 `allowed_obs_ids`。

`resection_batch.h` 里有一句注释说“只通过非 `twoview_ok` 边进入 Track 的观测会被排除”。实现并没有保存观测进入 Track 的路径。它检查的是当前有没有可靠影像邻居。一个经弱边进入的观测，如果碰巧连着 `twoview_ok` 邻居，仍会通过。

与本次任务无关、不要动的脏文件：

- `src/algorithm/CMakeLists.txt`
- `src/algorithm/modules/extraction/sift_gpu_extractor.cpp`
- `src/algorithm/modules/extraction/sift_input_image.cpp`
- `src/algorithm/modules/extraction/sift_input_image.h`
- `src/algorithm/modules/extraction/sift_input_image_test.cpp`

用户没有要求提交。不要自行 commit、push 或开 PR，除非用户另行要求。

## 4. 数据和已有结果

验证场景是 TUM-VI room1 全量：2821 张 512×512 OpenCV 鱼眼影像。

- 默认工程：`/tmp/isat-tumvi-room1-full/run`
- 仅 `twoview_ok` 配对建 Track：`/tmp/isat-tumvi-room1-full/twoview`
- `twoview_ok` 支持观测近似：`/tmp/isat-tumvi-room1-full/twoview-support`
- 离线多模型诊断：`/tmp/isat-tumvi-room1-full/split-diag`
- 动捕：`/home/recon/data/00scene/sfm/tumvi/dataset-room1_512_16/mav0/mocap0/data.csv`
- 相机链：`/home/recon/data/00scene/sfm/tumvi/dataset-room1_512_16/dso/camchain.yaml`

ATE 口径：动捕位姿按 IMU 在世界系，相机中心为 `R_ws * C_imu + p_ws`，再用相机中心做 Umeyama 相似变换。影像 index 不是时间顺序。三次增量重建都使用了 `--fix-intrinsics`。

| 实验 | Track | 观测 | 注册 | 中位 ATE | COLMAP 点数 | 最终像素 RMSE |
|---|---:|---:|---:|---:|---:|---:|
| 默认 E_ok Union-Find | 11274 | 1650389 | 1104/2821 | 0.00587 m | 5529 | 0.430 px |
| 仅 `twoview_ok` 边建 Track | 31101 | 1560169 | 2813/2821 | 0.00725 m | 26030 | 0.407 px |
| 默认 Track + `twoview_ok` 支持观测 | 11274 | 1650389 | 2490/2821 | 0.02583 m | 8258 | 0.727 px |

仅 `twoview_ok` 在原来那 1104 张影像上的中位 ATE 是 0.00431 m。支持观测实验把注册数拉高了，但三角化和 BA 仍在使用被并脏的默认 Track，所以精度变差。

默认构建加载 2410628 对，合并 124941337 条边，因同图冲突拒绝 16738036 条边。仅 `twoview_ok` 构建加载 791614 对。560 M 是旧注释里的规模，不是这次数据集的边数。

增量重建命令形态：

```bash
build/isat_incremental_sfm \
  -t <tracks.isat_tracks> \
  -p <images_all.json> \
  -m <pairs.json> \
  -g <geo_dir> \
  -o <output_dir> \
  -f <feat_dir> \
  --init-min-inliers 100 \
  --init-max-forward-motion 0.95 \
  --init-min-angle-deg 2 \
  --init-min-median-angle-deg 20 \
  --resection-min-inliers 30 \
  --fix-intrinsics -v
```

默认运行的完整命令在 `/tmp/isat-tumvi-room1-full/run/logs/run_20261225_023540/console.log`。

## 5. 已经完成的诊断

诊断使用建 Track 时的原始观测，加上已经收敛的位姿。已保存重建点本身是准的：抽样重投影中位误差约 0.7 px，超过 4 px 的观测为 0。

### 5.1 长度分布

默认 Track 最长 2354，中位长度 3，平均长度 146。

| 范围 | Track 占比 | 观测占比 |
|---|---:|---:|
| 长度 ≤ 64 | 74.4% | 2.53% |
| 长度 > 64 | 25.6% | 97.5% |
| 长度 > 255 | 19.1% | 90.6% |

仅 `twoview_ok` Track 中，长度 > 64 的 Track 仍包含 90.2% 的观测，最长 1967。强分量编号和逻辑 Track 都不能按 64 或 255 截断。编号至少用 16 位，长 Track 继续用现有观测归属表达。

### 5.2 默认 Track 里的强分量

这里的强分量来自已有的仅 `twoview_ok` Track，按 `(image, feature)` 对齐到默认 Track。没有进入 `twoview_ok` Track 的观测按单独强分量计算。这是近似，因为那次构建丢掉了非 `twoview_ok` 配对。

| 一个默认 Track 内的强分量数 | Track 占比 | 观测占比 |
|---|---:|---:|
| 1 | 32.4% | 0.86% |
| 2 | 29.8% | 0.97% |
| 3 | 6.6% | 0.55% |
| 4–8 | 6.0% | 2.46% |
| > 8 | 25.2% | 95.15% |

7617 条默认 Track 含有至少 2 个强分量。单个默认 Track 里最多有 451 个强分量。长度超过 64 的默认 Track 中，2867 / 2883 条含有多个强分量，强分量数中位数是 61。

### 5.3 多模型三角化

内点阈值 4 px。后续模型要求至少 4 个内点、最大交会角至少 2°，并且和已接受模型互相解释不了。位姿使用 twoview 重建的 2813 张已注册影像。

| 设置 | 至少 2 个模型 | 至少 3 个模型 | 后续模型收回的观测 |
|---|---:|---:|---:|
| 默认 Track，后续模型 ≥ 4 内点 | 3076 | 2787 | 586065 |
| 仅 `twoview_ok` Track，后续模型 ≥ 4 内点 | 4226 | 3213 | 478146 |

只抽第二个模型时，两边各自大约只能收回 17.8 万个已注册观测。强分量能切开默认 Track，但仅 `twoview_ok` Track 内部仍然经常包含多个可三角化模型。一个 Track 只保留一个三维点，丢掉的不只是第二个点。

诊断程序留在 `/tmp/isat_track_split_diag.cpp` 和 `/tmp/isat_track_split_diag`，不属于仓库。

## 6. 建议下一轮尝试的策略

下一轮 agent 的任务是把下面这套策略做成可运行实验，并和现有三组结果比较。先不要重写 TrackStore，也不要做 64 位图。

### 6.1 三个层次

| 层次 | 含义 | 保存什么 |
|---|---|---|
| 候选组 | 已验证匹配的 Union-Find 连通分量 | 现有 Track 范围，构建后观测集合固定 |
| 强分量 | 只由强匹配连起来的子集 | 每个观测一个强分量编号 |
| 逻辑 Track | 当前认为属于同一个三维点的观测 | 观测归属；组内可以有多个逻辑 Track |

强链接表示两个特征更可能是同一个物理点。`twoview_ok` 表示这对影像具备两视图三角化条件。第一版强边不要只取 `twoview_ok`。建议先把“E 内点，并且影像对几何一致”当作强关联候选，再单独用 `twoview_ok` 标记能否作为三角化种子。纯旋转匹配应能进入强分量；它不能单独生成三维点。

影像对可信度直接复用 View Graph：

- `twoview_ok && stable`
- `twoview_ok`
- 仅 E/F 通过
- 没有建立匹配

没有匹配过的影像对不能当成反对证据。

### 6.2 增量阶段

默认一个候选组只有一个逻辑 Track，正常路径和现在一致。

PnP 和三角化优先使用两类观测：

1. 与当前支持集属于同一强分量的观测
2. 所在影像与已注册支持影像存在 `twoview_ok` 关系的观测

只靠普通 Union-Find 连进来的观测可以后补，交给 RANSAC 和重投影判断。现有支持观测实验走的是第 2 类近似，注册变好但精度变差，因为三角化和 BA 仍使用完整的脏 Track。下一轮要把选择结果真正用到三角化和 BA，不能只过滤 PnP。

### 6.3 何时分裂

只有出现下面情况才考虑分裂：

- 稳健三角化失败，且已注册视图足够
- 三角化成功，但仍有至少 4 个说不通的已注册观测

先看这些观测落在哪些强分量里，再对分量单独三角化。新逻辑 Track 同时满足这些条件才接受：

- 至少 4 个内点
- 交会角足够
- 与原模型的交叉重投影中位误差至少 16 px
- 两点间距至少 5 cm，或按场景尺度给出同等严格的间距

达不到条件的观测留在组里等待。不要因为一次 BA 外点就拆 Track。

### 6.4 何时合并

只检查已经分裂的组。BA 或位姿更新之后，如果两个逻辑 Track 的交叉重投影和联合三角化都通过，就合并回去，并保留主 Track 编号。没通过就维持现状。

### 6.5 长 Track 的表示

观测坐标、影像编号、特征编号保持不动。分裂时只改观测归属。主分量保留原 Track 编号，新分量使用预留槽位。不要复制整个 TrackStore，不要扫描全部 Track 来找兄弟节点，不要保留历史 child。

## 7. 建议的实验顺序

1. 在 `isat_tracks` 做分级 Union-Find：先强边，后其余已验证边。保留弱观测，不要再像仅 `twoview_ok` 那次一样丢掉非 `twoview_ok` 配对。输出强分量编号，并重做第 5.2 节的直方图。
2. 用同一套默认几何和种子参数跑增量重建。PnP、三角化、BA 都使用强分量和影像对可信度。记录注册数、中位 ATE、点数、最终 RMSE、构建耗时和峰值内存。
3. 如果第 2 步的注册和精度都稳定，再打开组内逻辑分裂，重复同一套指标。
4. 另外用 Brown 小场景确认透视路径没有被改到。已有对照目录是 `/tmp/isat-t13/brown/`。

对照基线就是第 4 节的三行结果。新方案至少要同时看注册完整性和 ATE。只提高注册数、但 ATE 明显差于 0.00725 m，不能算成功。

## 8. 明确不要做的事

- 不要实现 64 节点位图、双层邻接矩阵或全局 CSR。
- 不要把 `twoview_ok` 重新变成 Track 合并的唯一条件。
- 不要恢复“弱边永不合并两个骨架 Track”的旧计划。该计划已被纯旋转问题否定。
- 不要在 Outlier 出现时立刻 Split。
- 不要改透视选点和 PnP 路径。
- 不要动无关的 extraction 脏文件。
- 不要在用户要求之前提交。

## 9. 相关代码

- Track 构建：`src/cli/isat_tracks.cpp`
- Track 存储：`src/algorithm/modules/sfm/track_store.h`
- Track 读写：`src/algorithm/io/track_store_idc.cpp`。当前保存路径曾把观测 flag 写成 `kAlive`，新 flag 如果要落盘，需要同时改保存和加载。
- 稳健三角化：`src/algorithm/modules/sfm/incremental_triangulation.cpp`。成功后只保留一个 XYZ，外点标成 `kRestorable`。
- 当前支持观测近似：`src/algorithm/modules/sfm/resection_batch.cpp`、`incremental_sfm_pipeline.cpp`
- View Graph 中的 `twoview_ok`：`src/algorithm/modules/sfm/view_graph.h`
- 旧图方案：`origin/feature/track-graph` 的 `c82555c`

## 10. 交付时要报告的内容

- 强边的具体定义
- 分级 Union-Find 后的 Track 数、观测数、强分量直方图
- 注册数、中位 ATE、点数、RMSE
- 与第 4 节三组基线的对比
- 透视路径是否保持不变
- 哪些结论仍待验证
