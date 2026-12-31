# 已标定视频输入和时序配对实验

2026-12-29。本机 jones-5090，RTX 5090 D v2，CUDA 12.8，Release，架构 120。起点为 `feature/video` 的 `89fb31e` 及两次设计记录至 `bff247a`，运行使用本次工作树中的实现。生成数据使用 NumPy 2.4.5 和 Python OpenCV 4.13.0。几何指定 bearing-cuda。针孔可走 cuda-ba，鱼眼 BA 日志明确回退到 Ceres。详见[完整报告](../report/video-sequence/README.md)和[逐次记录](../report/video-sequence/runs.csv)。

|模型|组别|注册|配对|总秒数中位数（范围）|位置 RMSE 中位数，优化前 → 优化后 mm|
|---|---|---:|---:|---:|---:|
|针孔|全连接|18/18|153|8.5761 (8.4583–8.6306)|0.203550 → 0.137371|
|针孔|时序|18/18|87|8.1707 (8.1455–8.2744)|0.168069 → 0.134670|
|针孔|时序加检索|18/18|153|9.2283 (9.1370–9.3519)|0.210290 → 0.130102|
|鱼眼|全连接|18/18|153|6.4458 (6.4378–6.4655)|2.021564 → 1.547075|
|鱼眼|时序|18/18|87|6.0441 (6.0144–6.8181)|2.041337 → 1.587147|
|鱼眼|时序加检索|18/18|153|7.0926 (7.0261–7.2584)|2.033176 → 1.630857|

全连接为普通图像入口。两种视频模式均保留全部帧。以下命令用新的输出根目录复现。初次视频运行目录名省略后缀 1，评测脚本兼容。运行时部分编译与实验重叠，短序列耗时只作功能基线。实验后将视频默认配对设为 temporal，实验命令显式选择配对模式。

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DCMAKE_CUDA_ARCHITECTURES=120
cmake --build build -j6
build/isat catalog
root=$(mktemp -d)
python3 benchmarks/video/scene.py "$root"
for model in brown opencv_fisheye; do
  d="$root/$model"
  for rep in 1 2 3; do
    for mode in full temporal retrieval; do
      args=(--video "$d/images" --video-pairing "$mode")
      if [ "$mode" = full ]; then args=(-i "$d/images" --exhaustive-match); fi
      LC_ALL=C /usr/bin/time -v build/isat_sfm "${args[@]}" --camera "$d/camera.json" \
        -w "$d/$mode$rep" --geometry-backend bearing-cuda > "$d/$mode$rep.log" 2>&1 || exit 1
    done
  done
  python3 benchmarks/video/check_revisit.py build/isat_tracks "$d/retrieval1"
done
python3 benchmarks/video/evaluate.py "$root" > "$root/runs.csv"
ctest --test-dir build --output-on-failure -j3
```

数据 SHA-256 按相机 JSON、再按文件名字典序拼接 images 内所有文件计算。针孔为 `46288828144a301a1b55083a23d3c7c7552e9aadeb3f14c8e12ee4481b8226eb`，鱼眼为 `0e1898d404faf49ca77c7175410a4ff1b4aa2892621fc3ef7a0339529af3bb0f`。

## 可变帧率检查

用针孔图像按文件名编码，检查解码后显示时间为 0 至 0.32 秒每帧 0.04 秒，此后至 1.04 秒每帧 0.08 秒。间隔为 2 时选出 9 帧，31 个候选对，9/9 注册，4.443 秒，峰值 RSS 490684 KiB。仅运行一次，验证输入路径，不用于精度比较。

```bash
d="$root/brown"
ffmpeg -loglevel error -framerate 25 -i "$d/images/view-%02d.png" \
  -vf 'setpts=if(lt(N\,9)\,N\,2*N-8)' -fps_mode vfr -c:v ffv1 "$d/vfr.mkv"
python3 scripts/decode_video.py "$d/vfr.mkv" "$d/decoded" --camera "$d/camera.json"
/usr/bin/time -v build/isat_sfm --video "$d/decoded" --video-stride 2 \
  --camera "$d/camera.json" -w "$d/vfr-work" --geometry-backend bearing-cuda
```

44 项 CTest 全部通过，含真实项目导入、清单顺序、缺帧、窗口、分段、来源合并、续跑和原图像流程。未找到 recon 上的三组数据，本次仅有合成验证。MH_01、MH_05 均未运行。保留原计划门槛，未验证发布打包。
