# ETH3D 第二批当前 SHA 回归

执行日期：2026-12-29（Asia/Shanghai）

## 目标与边界

- 唯一 checkout：`/home/recon/Git/04jones/InsightAT`
- 分支 / commit：`feature/pinhole` / `c7bca9551874232a951e2cb53ea6622351e4e3fe`
- 开始前及结束时 `git status` 均干净；未切到或合并 `main`，未修改源码、仓库文档或数据源。
- 2026-10 的 ETH3D `13/13` 是非目标代码结果，不计入本次回归。本次所有被计数的成功运行均以指定 SHA 构建的二进制完成。
- 首次数据/磁盘预检时 `/home` 可用约 77 GiB、`/tmp` 可用约 13 GiB；运行保护门槛见文末。
- 场景：`delivery_area`（44 张）和 `terrains`（42 张）。样图核对中，delivery_area 有大面积重复金属门板；terrains 含地形浮雕/走廊等结构，表面与几何变化更丰富。两者图像和位姿条目均完整，元数据均标为 PINHOLE / metric。
- 数据从既有只读路径复用，无 ETH3D 重复下载：`/home/recon/vrdata2/000_open_datasets/ETH3D/wai_eth3d/{delivery_area,terrains}`。
- **误差口径限制：**这些 WAI 场景的 `scene_meta.json` 由 WAI 转换流程产生，提供外部 SfM 参考位姿；不是独立测量的相机位姿真值。因此下列数字只能称作“对外部参考位姿的 Sim(3) 对齐误差”，不能冒称独立 survey GT 误差。当前数据包未提供可确认独立的相机位姿 GT。

## 输入清单

- 完整逐图像路径、文件 SHA-256、尺寸、格式、字节数和相机内参记录：`input-manifest.json`
- 清单文件 SHA-256：`2fbc155affd1a5a05c6525af4eccc88b24e512bb626cbed4b91cde777d90c213`
- `delivery_area`：44 张，529,550,276 bytes；有序图像列表 SHA-256 `c65ca59d1295e9bbd788aa3b3c3468d53b5d3050f0e1d28d99d4d7f584f33a18`；scene_meta SHA-256 `b4208b0de21b4ee97ef078efe3d016d4898fd1cf276907ba06821bbb8ec004c4`。
- `terrains`：42 张，467,387,571 bytes；有序图像列表 SHA-256 `ebf4d22dfb785193da68fe374e1fba34b5848fe2d694f08ca79a3e3a8004af1f`；scene_meta SHA-256 `665251afaedf5038beb59119e3259beac7e34b34fe773391108f84474f3ff2fc`。
- 两景均有与输入图像一一对应的完整 `camera_to_world` 条目；相机模型均为 PINHOLE。图像可解码核验及逐文件 hash 见上述 manifest。

## 构建

初次只构建 `isat_sfm` 后，发现工作树中其它辅助 CLI 仍是 2026-12-02 的旧二进制；首次运行在 extract 阶段因旧 `isat_extract` 不识别 `--image-list` 而退出。失败日志保留于 `runs/delivery_area-r1/runner-delivery_area.log` 与 `runs/delivery_area-r1/artifacts/isat_sfm.log`。随后在同一 checkout 执行全量增量构建并确认二次构建无剩余目标。

- 命令：`cmake --build build -j4`
- 首次目标构建命令：`cmake --build build --target isat_sfm -j4`
- 完整构建日志：`build-all.log`
- 配置：Release、GCC `/usr/bin/c++`、CUDA Toolkit 12.8；`INSIGHTAT_ENABLE_SIFTGPU=ON`、`SIFTGPU_ENABLE_CUDA=ON`、CUDA architectures `60-virtual;61-virtual;70-virtual;75-virtual;80-virtual;86-virtual;89-virtual;90-virtual;120-virtual`、`WITH_BENCHMARK=OFF`。
- 构建目标 SHA：`c7bca9551874232a951e2cb53ea6622351e4e3fe`
- 二进制 SHA-256：`isat_sfm` `3cf3c5e9abd726ea5e1ae04c4caeadd44f7ce67b2c9accedd0a0025d35ddd911`；`isat_extract` `d5d623ef27a0559ecf1c5bdba72574386d14a67cf57252f30e1fe06fe85a113d`；`isat_match` `15feb4f541602ff7d6089dd758bc39df38843b56ee8eb771cd4451bae6df6ad8`；`isat_tracks` `1741e94a13542b1f66fbc114875d587f39d6e25faa839cb2c349e229105c9393`。

## 实际运行与结果

可复现的受保护启动形式（每次使用独立输出目录）：

```bash
INSIGHTAT_TARGET_COMMIT=c7bca9551874232a951e2cb53ea6622351e4e3fe \
python3 /tmp/insightat-second-batch/eth3d-expansion/run_with_resource_guard.py \
  <scene> \
  /home/recon/data/eth3d-prj/feature-pinhole-c7bca955-second-batch/<scene>-<run> \
  /tmp/insightat-second-batch/eth3d-expansion/runs/<scene>-<run>
```

四次成功 run 的实际启动命令：

```bash
INSIGHTAT_TARGET_COMMIT=c7bca9551874232a951e2cb53ea6622351e4e3fe python3 /tmp/insightat-second-batch/eth3d-expansion/run_with_resource_guard.py delivery_area /home/recon/data/eth3d-prj/feature-pinhole-c7bca955-second-batch/delivery_area-r2 /tmp/insightat-second-batch/eth3d-expansion/runs/delivery_area-r2
INSIGHTAT_TARGET_COMMIT=c7bca9551874232a951e2cb53ea6622351e4e3fe python3 /tmp/insightat-second-batch/eth3d-expansion/run_with_resource_guard.py terrains /home/recon/data/eth3d-prj/feature-pinhole-c7bca955-second-batch/terrains-r1 /tmp/insightat-second-batch/eth3d-expansion/runs/terrains-r1
INSIGHTAT_TARGET_COMMIT=c7bca9551874232a951e2cb53ea6622351e4e3fe python3 /tmp/insightat-second-batch/eth3d-expansion/run_with_resource_guard.py terrains /home/recon/data/eth3d-prj/feature-pinhole-c7bca955-second-batch/terrains-r2 /tmp/insightat-second-batch/eth3d-expansion/runs/terrains-r2
INSIGHTAT_TARGET_COMMIT=c7bca9551874232a951e2cb53ea6622351e4e3fe python3 /tmp/insightat-second-batch/eth3d-expansion/run_with_resource_guard.py terrains /home/recon/data/eth3d-prj/feature-pinhole-c7bca955-second-batch/terrains-r3 /tmp/insightat-second-batch/eth3d-expansion/runs/terrains-r3
```

每次 run 后的评估命令：

```bash
python3 benchmarks/eth3d/evaluate_wai_eth3d_poses.py --poses /home/recon/data/eth3d-prj/feature-pinhole-c7bca955-second-batch/delivery_area-r2/prj/delivery_area/poses.json --output-dir /tmp/insightat-second-batch/eth3d-expansion/delivery_area-r2/evaluation
python3 benchmarks/eth3d/evaluate_wai_eth3d_poses.py --poses /home/recon/data/eth3d-prj/feature-pinhole-c7bca955-second-batch/terrains-r1/prj/terrains/poses.json --output-dir /tmp/insightat-second-batch/eth3d-expansion/terrains-r1/evaluation
python3 benchmarks/eth3d/evaluate_wai_eth3d_poses.py --poses /home/recon/data/eth3d-prj/feature-pinhole-c7bca955-second-batch/terrains-r2/prj/terrains/poses.json --output-dir /tmp/insightat-second-batch/eth3d-expansion/terrains-r2/evaluation
python3 benchmarks/eth3d/evaluate_wai_eth3d_poses.py --poses /home/recon/data/eth3d-prj/feature-pinhole-c7bca955-second-batch/terrains-r3/prj/terrains/poses.json --output-dir /tmp/insightat-second-batch/eth3d-expansion/terrains-r3/evaluation
```

实际 runner 调用会转到：

```bash
/home/recon/miniconda3/envs/py39/bin/python3 -u \
  /home/recon/Git/04jones/InsightAT/benchmarks/eth3d/run_wai_eth3d_batch.py \
  /home/recon/vrdata2/000_open_datasets/ETH3D/wai_eth3d \
  /home/recon/data/eth3d-prj/feature-pinhole-c7bca955-second-batch/<scene>-<run> \
  --isat-bin /home/recon/Git/04jones/InsightAT/build --scene <scene>
```

每次成功时 `isat_sfm` 实际 argv 为：

```bash
/home/recon/Git/04jones/InsightAT/build/isat_sfm \
  -i <output>/prj/<scene>/images -w <output>/prj/<scene>/work \
  --undistort --binary
```

| 场景 / run | 完成时间（+08:00） | 全流程墙钟 | 注册 | 外部参考位姿误差（非独立 GT） | 峰值进程树 RSS | 退出 / 保护 |
|---|---:|---:|---:|---:|---:|---|
| delivery_area-r2 | 20:40:27–20:46:25 | 357.5 s | 44/44 (100%) | position RMSE 0.039712 m；rotation RMSE 0.136961° | 1.76 GiB | exit 0；未触发 |
| terrains-r1 | 20:47:18–20:52:41 | 320.8 s | 42/42 (100%) | position RMSE 0.005612 m；rotation RMSE 0.218309° | 1.80 GiB | exit 0；未触发 |
| terrains-r2 | 20:52:48–20:58:09 | 320.5 s | 42/42 (100%) | position RMSE 0.005731 m；rotation RMSE 0.217910° | 1.76 GiB | exit 0；未触发 |
| terrains-r3 | 20:59:07–21:04:28 | 320.3 s | 42/42 (100%) | position RMSE 0.005675 m；rotation RMSE 0.217114° | 2.09 GiB | exit 0；未触发 |

`terrains` 三次运行的 position RMSE 中位数 / 范围为 0.005675 m / 0.005612–0.005731 m；rotation RMSE 中位数 / 范围为 0.217910° / 0.217114–0.218309°。三次均注册 42/42。

完整逐阶段计时位于各 run 的 `runs/<scene>-<run>/artifacts/sfm_timing.json`。例如 `terrains-r1` 的 seed-eval 221.862 s、incremental SfM 84.786 s；`delivery_area-r2` 分别为 248.907 s、90.957 s。`extract` 在 timing 文件中有两个条目，保留原始名称和拆分值，不合并伪造为单阶段。

## 结果目录索引

- 顶层逐图输入：`input-manifest.json`
- 构建日志：`build.log`（首次单目标构建）、`build-all.log`（完整增量构建）
- 首次旧辅助二进制失败：`runs/delivery_area-r1/`
- 成功运行原始日志、资源轨迹、资源摘要和关键产物：
  - `runs/delivery_area-r2/`
  - `runs/terrains-r1/`
  - `runs/terrains-r2/`
  - `runs/terrains-r3/`
- 位姿汇总、逐图像 CSV 与外部参考误差：
  - `delivery_area-r2/evaluation/`
  - `terrains-r1/evaluation/`
  - `terrains-r2/evaluation/`
  - `terrains-r3/evaluation/`
- 原始完整项目输出（包含 work 数据及 `run.json`）：`/home/recon/data/eth3d-prj/feature-pinhole-c7bca955-second-batch/`
- 资源保护线：进程树 RSS 10 GiB、MemAvailable 12 GiB、`/home` 空间 20 GiB、`/tmp` 空间 5 GiB；全部成功运行的峰值 RSS 均不超过 2.09 GiB，磁盘/内存下限未触发。

## 航拍小样获取状态

- ISPRS 官方说明页确认 Dortmund 数据有公开的校准、GCP/CP 与 UAV 影像信息；其官方分享仍指向 `eostore.itc.utwente.nl:5001`。对官方链接使用普通严格 TLS 请求（未使用 `-k`）失败，curl exit 60：`unable to get local issuer certificate`。此前同一官方主机证书记录显示有效期止于 2024-08-30。未下载、未绕过 TLS。
- 另检索到 EuroSDR RPAS Wards Hill Quarry 数据集：Zenodo 元数据显示约 43.1 GB，独立测量 CP、GCP/CP 坐标表和 DJI XMP 相机标定候选可用；但 recon 对 `https://zenodo.org/api/records/10059050` 返回 HTTP 403，未取得数据。记录页面可作为后续候选：`https://zenodo.org/records/10059050`。
- 用户给出的 SSH 路径通过严格主机密钥校验和 BatchMode 只读检查成功：`ssh -p 2224 jones@huyang3000.synology.me`；目标 5090 主机名 `jones-5090`，`/tmp` 尚有 112 GiB 可用，目标输入目录当前不存在。因为 recon 没有安全取得的航拍图像，本次没有创建目标目录或传输文件。
- 航拍清单、文件哈希与可用检查点：**无已取得输入**。继续的前置条件是提供 recon 可通过可信 TLS 获取的官方源，或允许 Zenodo 403 的合法处理渠道；不能用证书绕过替代。
