# 真实视频流选帧、建图和逐帧定位

2026-12-30，jones-5090 本机。开发分支 codex/video-reconstruction，起点 `bff247a` 加本次工作树实现。[设计与命令](../design/video.md) · [完整实验分析](../report/video-flow/README.md) · [各轮结果](../report/video-flow/runs.json)。

## 历史依据

按用户本轮要求复用 Git 中的全帧结果。开始时按旧计划启动过 fr1 全帧，收到新要求后在匹配阶段停止，不使用该部分结果。未重新执行历史全帧或固定抽帧基线。历史机器、代码、标定和计时边界不同，不能据此计算受控加速比。

|序列|历史记录|注册和位置 RMSE|耗时口径|
|---|---|---|---|
|fr1_xyz|[929ee19 的序列报告](../report/pinhole-targeted-evaluation-2026-12-29/README.md)|798/798，12.509 mm，未强制传入相机|全程 1825.367 s|
|room1|[0b8973c 最终优化记录](2026-12-27-fisheye-final-refinement.md)|2821/2821，5.41 → 4.85 mm|原增量 1109.34 s，新增阶段 293.88 s|
|room2|同上|2882/2882，15.91 → 4.52 mm|原增量 964.67 s，新增阶段 418.77 s|

## 数据和复现

从 [TUM RGB-D](https://webshare.cvg.cit.tum.de/g/rgbd/dataset/freiburg1/) 和 [TUM-VI 官方 512×512 Euroc 目录](https://cdn2.vision.in.tum.de/tumvi/exported/euroc/512_16/) 下载。本机缓存位于 build/video-data，不纳入版本库。仅展开 RGB 或 cam0、相应时间清单、动捕及标定。room1/2 的 camchain.yaml 与 mocap0/data.csv 和仓库历史归档 reference.tar.xz 对应文件逐字节相同。

- rgbd_dataset_freiburg1_xyz.tgz SHA-256 `a0236d97b8c30cd93b653656d2b6c293ff7c982a4130ef2a1a8beecdb124ef98`。
- dataset-room1_512_16.tar 官方 MD5 `51d2b8d93ee4ada47ec0b2d10115dcf8`，校验通过。
- dataset-room2_512_16.tar 官方 MD5 `412ec1596f2973a5cefac6a351a43486`，校验通过。

Release，CUDA 12.8，RTX 5090 D v2，架构 120。光流和逐帧 PnP 使用 Python OpenCV 4.13.0，4 线程，随机种子 42，NumPy 2.4.5。鱼眼评测需要 PyYAML。SIFT、匹配和标定几何使用 GPU，鱼眼 BA 回退到 Ceres。固定内参文件见 [fr1](../../benchmarks/video/cameras/fr1.json) 和 [tumvi](../../benchmarks/video/cameras/tumvi.json)。fr1 使用[官方 RGB 标定](https://cvg.cit.tum.de/data/datasets/rgbd-dataset/file_formats)，畸变使用 OpenCV 顺序。

从仓库根目录运行，数据目录保留解压后的官方目录名。运行时的 fr1.json、room1.json、room2.json 是下述两份相机文件的副本。

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DCMAKE_CUDA_ARCHITECTURES=120
cmake --build build -j4
build/isat catalog
data=build/video-data
out=$(mktemp -d)
for name in fr1 room1 room2; do
  if [ "$name" = fr1 ]; then
    scene="$data/rgbd_dataset_freiburg1_xyz"
    frames="$scene/rgb"
    unit=s
    cam=fr1
  else
    scene="$data/dataset-${name}_512_16"
    frames="$scene/mav0/cam0/data"
    unit=ns
    cam=tumvi
  fi
  /usr/bin/time -v python3 scripts/video_sfm.py "$frames" --time-unit "$unit" \
    --camera "benchmarks/video/cameras/$cam.json" -w "$out/$name" \
    --geometry-backend bearing-cuda --pairing retrieval >"$out/$name.log" 2>&1 || exit 1
  python3 benchmarks/video/trajectory.py "$scene" "$out/$name" \
    --per-frame "$out/$name.csv.gz" > "$out/$name.json"
done
ctest --test-dir build --output-on-failure -j3
```

## 视频模式测量

三组最终视频任务依次运行，显式开启检索，单位为秒、毫米。包含选帧、重建和逐帧定位，不含下载解压。每组为最终版本一次独立运行，无重复统计意义。room1 期间短暂重叠了合成视频冒烟，room2 期间有 CTest。对照与定位回放见完整报告。

|序列|关键帧注册|另解 PnP|选帧 / SfM / 定位|总秒数|关键帧优化前 → 后 RMSE|逐帧 RMSE|
|---|---:|---:|---:|---:|---:|---:|
|fr1_xyz|63/63|735|5.08 / 22.03 / 10.83|37.95|9.715 → 9.242|9.176|
|room1|229/229|2592|14.27 / 32.09 / 24.60|71.00|5.502 → 4.406|5.660|
|room2|237/237|2645|14.96 / 33.03 / 26.50|74.52|4.444 → 3.700|4.749|

45 项 CTest 通过。用前次[可变帧率样例](2026-12-29-video-sequence.md)运行视频文件入口，11 帧注册、另解 7 帧，18/18，耗时 6.488 s。复用其固定间隔 2 的 9 帧旧地图单独执行 `--localize-only`，初次 17/18，加入 SIFT 回退后末帧获得 186 个内点，18/18。未将这些样例计入真实序列统计。
