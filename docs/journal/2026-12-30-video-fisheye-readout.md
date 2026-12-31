# 鱼眼行时间估计与补偿验证

基于 ae171f0，jones-5090，RTX 5090 D v2 主机，使用现有 bearing-cuda 缓存。新增阶段运行 OpenCV、NumPy 和 CPU Ceres。两条序列并发，计时包含本次读出实验需要的计算，不含生成父图和数据下载。完整配置、失败分析、统计与逐帧文件见[鱼眼行时间报告](../report/video-fisheye-readout/README.md)。

沿用[交接缓存](2026-12-30-video-accuracy-handoff.md)。room1、room2 全序列既有位置 RMSE 分别为 5.096 和 4.542 mm，覆盖 2814/2821 和 2873/2882，未重跑基线。注入实验只重放观测。初版权重在两组零延迟对照上误估 1.071 和 1.247 ms，最终两组均选择零。正反向 20 ms 注入后误差绝对值均小于 0.25 ms。真实图像仅重建各自首 300 帧，耗时 10.35 和 15.75 s，RMSE 分别为 2.372、2.809 mm。两类实验分别比较像素和位置，不能跨窗口或跨指标计算提升比例。

在仓库根目录执行，使用新的输出目录。单窗实验直接从该窗提取所有观测，设 ranges 为空避免重复读入，关闭补匹配。原始时间戳已由父图从纳秒转换为秒。使用原 30 条 PnP 内点门槛。

```bash
cmake --build build --target isat_video_ba -j6
build/isat catalog
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=2
cache=/tmp/insightat-video-eval
out=build/readout-fisheye-test
mkdir -p "$out"
for w in room1 room2; do
  p="$cache/multi/$w-tiles/0-300"
  d="$out/init-$w"
  mkdir -p "$d/video"
  cp "$p/video/poses.json" "$d/video/"
  cp "$cache/var/fallback/$w/camera.json" "$d/"
  echo '{"status":"complete","ranges":[]}' >"$d/video/summary.json"
  python3 benchmarks/video/readout_injection.py "$cache/var/fallback/$w" >"$out/$w-injection.json"
  python3 scripts/video_global.py "$p" "$d" "$out/$w" --serial-ba --neighbors 0 \
    --dense-readout --readout-ms 10 --estimate-readout 2
  python3 benchmarks/video/trajectory.py "build/video-data/dataset-${w}_512_16" "$out/$w" \
    --submaps --per-frame "$out/$w.csv.gz" >"$out/$w.json"
  python3 benchmarks/video/covisibility.py "$out/$w" "$out/$w-edges.csv"
done
python3 scripts/test_video_global.py
ctest --test-dir build --output-on-failure -j3
```

13 项统一视频单测和 48 项 CTest 均通过。合成测试覆盖鱼眼雅可比数值差分、近边缘无效射线、零与双向读出、原始像素保留、三角化、原生 BA 和 PnP。
