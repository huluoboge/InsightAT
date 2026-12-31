# 视频统一观测、三角化与全局 BA

基于 feature/video 8e0b8fc。环境、数据和缓存沿用[子图重建](2026-12-30-video-submaps.md)及 [P0](2026-12-30-video-quality.md)。只运行新的统一地图实验。原始对照来自归档，未重跑 baseline。详见[结果与逐帧文件](../report/video-global/README.md)。

## 复现

```bash
cmake --build build --target isat_video_ba -j6
build/isat catalog
ctest --test-dir build --output-on-failure -j3
cd build/video-data
export OPENBLAS_NUM_THREADS=1
python3 ../../scripts/video_global.py room-flow room-tiles global1
python3 ../../scripts/video_global.py room-flow p0-kf global-kf
for w in global1 global-kf; do
  python3 ../../benchmarks/video/trajectory.py rgbd_dataset_freiburg1_room "$w" \
    --submaps --per-frame "$w.csv.gz" > "$w.json"
  python3 ../../benchmarks/video/covisibility.py "$w" "$w-edges.csv"
done
```

两组都从 room-flow 读取原始特征与轨迹，均不读取它的逐帧位姿。第二组以此前移除父图逐帧结果后合成的 p0-kf 为初值，窗口缓存和父图选帧相同。原有合并时间分别见历史记录，未计入本次耗时。固定 Brown 模型，OpenCV 与 Ceres 各设 6 线程，CPU 执行。逐帧组匹配与读入 4.53 s，建图 10.80 s，合计含定位 28.54 s。仅关键帧组分别为 4.32、14.76、32.24 s。未计首次选帧、特征提取、局部建图及外部评测。47 项 CTest 全部通过。

补匹配用缓存 SIFT、0.78 比率、互为最近邻和去畸变后 MAGSAC 基础矩阵验证，阈值 1.5 px，至少 15 个内点。按视线距离最小二乘三角化，法矩阵最小特征值须大于 0.00012，初筛正深度及 25 px 内观测。三轮 Huber 分别为 4、1.5、1 px，轮后筛选 6、3、3 px，单点至少两条观测。每轮最多 50 次迭代，逐帧组第二轮、仅关键帧组前两轮触及上限，两组末轮均收敛。末轮去掉相机到点距离低于全体中位数 5% 的观测以排除塌缩点，再按原门槛定位。

## 探索记录

以下为逐帧初值上的开发试验。不同方案同时改变了筛选方式或迭代轮数，不能将全部差异归因于单一参数。只保留完整覆盖且位置精度较好的三轮方案。探索版本不作为公开参数。

|试验|全帧位置 RMSE mm|结论|
|---|---|---|
|仅补未共窗的 4 邻域，未清除塌缩点|78.71|末轮增加距离筛选后为 78.75|
|中途重新三角化全部轨迹|86.66|没有改善|
|双视线候选稳健初值|102.81|只定位 1360 帧，缺 849、850|
|8 邻域、每轮距离筛选、四轮 BA|100.18|增加匹配范围没有得到更好的结果|
|同窗也匹配、每轮距离筛选|85.76|旋转 RMSE 降至 3.20°，位置退化|
|基于最终地图做双向局部光流亚像素修正，再优化两轮|85.52|像素残差降低，轨迹精度退化|

最终两个输入的历史位置 RMSE 为 123.29 和 180.73 mm，新结果为 78.75 和 81.31 mm。后者峰值仍有退化。该阶段保留为实验入口，未替换默认管线。
