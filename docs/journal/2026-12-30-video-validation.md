# 视频流扩展验证

沿用[原实验](2026-12-30-video-flow.md)的本机环境、相机、数据源、真值协议和 CUDA 配置，未重跑已记录基线。[完整分析](../report/video-validation/README.md)和[逐次耗时与误差](../report/video-validation/runs.json)。room4 的[历史隔帧结果](2026-12-27-fisheye-room4-room6-tests.md)为 1114 张，最终位置 RMSE 4.82 mm，前端 842.94 s，建轨 29.26 s，增量含最终阶段 230.34 s。此次全视频输入和求解方式不同，不计算加速比。

|新增官方包|校验|
|---|---|
|rgbd_dataset_freiburg1_desk.tgz|SHA256 e983d6830916e66dc4a46a71368046b149b283de87769690e7aa4e0b9483530c|
|rgbd_dataset_freiburg1_room.tgz|SHA256 5ace47a1d2e53696bc939a84999293a04a7226958e848a609666691fd3cc38da|
|dataset-room4_512_16.tar|官方 MD5 8e2ec2c35ee40a54c9aaa5bc2b3c9d8c 通过|
|dataset-corridor1_512_16.tar|官方 MD5 05fb167d21b21fb68af6f674cd5afe9f 通过|

两份 camchain.yaml 均与 room1 逐字节一致。从仓库根目录执行，按需替换序列名。fr1_room 原始异常结果在加入质量检查前取得，当前版本会拒绝。目录片段初测使用只包含区间内图片的符号链接目录，等效范围见报告。扩展段直接用新参数。CUDA 同时有其他任务，计时仅供参考。

```bash
cd build/video-data
for seq in desk room room4 corridor1; do
  scene=rgbd_dataset_freiburg1_$seq
  images=rgb camera=fr1 unit=s
  extra=()
  if [[ $seq == room4 || $seq == corridor1 ]]; then
    scene=dataset-${seq}_512_16
    images=mav0/cam0/data camera=tumvi unit=ns
  fi
  if [[ $seq == corridor1 ]]; then extra=(--endpoints); fi
  /usr/bin/time -v python3 ../../scripts/video_sfm.py "$scene/$images" \
    --camera "../../benchmarks/video/cameras/$camera.json" --time-unit "$unit" \
    --pairing retrieval --geometry-backend bearing-cuda -w "$seq-flow" || continue
  python3 ../../benchmarks/video/trajectory.py "$scene" "$seq-flow" \
    "${extra[@]}" --per-frame "$seq-flow.csv.gz" > "$seq-flow.json"
done
python3 ../../scripts/video_sfm.py rgbd_dataset_freiburg1_room/rgb \
  --camera ../../benchmarks/video/cameras/fr1.json --time-unit s --pairing retrieval \
  --geometry-backend bearing-cuda --frame-range 440 660 --parallax 0.65 -w room-bridge
```

corridor1 默认地图在增加长缺口限制前启动，复用同一地图调用 `python3 ../../scripts/video_sfm.py --localize-only -w corridor1-flow` 验证修正。加密版在首次调用增加 `--budget 1100 --keyframes-only`，然后单独重放定位。两次评测都传 `--endpoints`。中段诊断增加 `--frame-range 2200 2600`，评测不传 endpoints。各实验使用不同空工作目录。
