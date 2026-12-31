# TUM fr1 视频逐行曝光补偿

基于 [5677d16 的交接记录](../../journal/2026-12-30-video-accuracy-handoff.md)，复用对应窗口、特征与轨迹。历史数字直接取自交接缓存。新实验对三条序列采用相同的正向 16.67 ms 全帧读出假设。只使用 RGB，真值只用于评分。各次全程只拟合一次 Sim(3)。[复现及探索记录](../../journal/2026-12-30-video-readout.md)。

2026-12-31 在同一主机、同一缓存上复测默认关闭路径。命令不加 `--readout-ms`、`--serial-ba`、`--dense-readout`、`--estimate-readout`。统计文件里 `readout_ms` 为 0，`serial_ba` 与 `dense_readout` 为假。xyz、desk、room1、room2 与交接数字一致。fr1_room 覆盖仍完整；逐帧 63.589 mm，仅关键帧 62.768 mm，相对交接的 62.946 mm 和 64.881 mm 落在此前同序列六线程复跑的变动范围内。

|默认关闭|已解 / 输入|有真值样本|位置 RMSE mm|交接 mm|
|---|---|---:|---:|---:|
|fr1_room 逐帧|1362/1362|1362|63.589|62.946|
|fr1_room 仅关键帧|1362/1362|1362|62.768|64.881|
|fr1_xyz|798/798|796|9.013|9.013|
|fr1_desk|613/613|613|15.698|15.698|
|room1|2814/2821|2749|5.096|5.096|
|room2|2873/2882|2564|4.542|4.542|

|序列和父图初值|已解 / 输入|真值样本|原 → 新位置 RMSE mm|P95 mm|最大 mm / 帧序号|旋转 RMSE|缓存后耗时 s|
|---|---|---|---|---|---|---|---|
|fr1_room 逐帧|1362/1362|1362|62.946 → 32.398|58.333|104.722 / 196|1.907°|46.32|
|fr1_room 仅关键帧|1362/1362|1362|64.881 → 35.739|69.640|100.787 / 849|2.538°|46.17|
|fr1_xyz|798/798|796|9.013 → 6.021|11.307|25.950 / 76|1.640°|38.23|
|fr1_desk|613/613|613|15.698 → 10.029|17.746|29.496 / 355|1.784°|25.48|

两组 fr1_room 的 458 个关键帧位置 RMSE 分别为 31.824、36.242 mm，904 个 PnP 帧分别为 32.686、35.481 mm。逐帧组第 574 帧从 164.623 降至 71.70 mm，仅关键帧组第 807 帧从 170.333 降至 76.87 mm。两组全段 RMSE 均低于交接记录中的 49 mm 对照值。该实验是离线全局优化，序列参与了开发，无法据此推断在线性能或其他设备精度。仍分别有 162 和 171 帧误差超过 50 mm。

## 方法和边界

使用已有两轮三角化与全局 BA 的结果，对相邻关键帧的相对旋转取对数，结合时间戳和中心差分估计相机系角速度与平移速度。按行距中心的相对位置乘有符号读出时间，沿单位视线的一阶运动反向修正至中间行。重新三角化全部原始轨迹后近似得到距离，计算平移补偿时距离下限取中位数的十分之一，避免退化点放大修正。对修正后的观测再执行既有三轮 BA。保留原坐标用于光流与 SIFT，在 PnP 前根据相邻优化关键帧插值的运动和地图点距离修正目标观测。匹配、三角化、BA 筛选、注册与 PnP 门槛均保留。

逐帧组最终保留的关键帧观测修正量中位数为 0.99 px，P95 为 3.83 px。该模型假设时间戳对应中间行，帧内速度近似不变。16.67 ms 是实验假设，未从传感器独立标定。模型没有估计时间偏移，也不处理切镜头和曝光期间的运动模糊。补偿默认关闭。Brown 和 OpenCV 鱼眼都可以显式打开。鱼眼只验证了注入实验和各自前 300 帧，见[鱼眼报告](../video-fisheye-readout/README.md)。真实滚动快门鱼眼未验证。部分 BA 达到 50 次迭代上限，仍返回可用解。重投影和 PnP 像素残差按补偿后坐标计算。

## 数据

|输入|评分|重建统计|逐帧|位姿|
|---|---|---|---|---|
|逐帧初值|[JSON](room.json)|[JSON](room-summary.json)|[CSV](room.csv.gz)|[JSON](room-poses.json.gz)|
|仅关键帧初值|[JSON](kf.json)|[JSON](kf-summary.json)|[CSV](kf.csv.gz)|[JSON](kf-poses.json.gz)|
|xyz|[JSON](xyz.json)|[JSON](xyz-summary.json)|[CSV](xyz.csv.gz)|[JSON](xyz-poses.json.gz)|
|desk|[JSON](desk.json)|[JSON](desk-summary.json)|[CSV](desk.csv.gz)|[JSON](desk-poses.json.gz)|

## 重复运行

默认六线程的第二次运行，[逐帧组](room-repeat.json)为 33.786 mm，[仅关键帧组](kf-repeat.json)为 55.035 mm。后者未稳定低于 49 mm。相同数据和参数在本机启用 `--serial-ba` 后各跑两次，对应的 model.npz 和 video/poses.json 的 SHA-256 均逐文件一致，覆盖均为 1362/1362。推荐精度复现实验使用此选项。该对照只验证同一主机的重复性，多线程解的敏感性仍然存在。

|单线程 Ceres|位置 RMSE mm|P95 mm|最大 mm|旋转 RMSE|两次耗时 s|
|---|---|---|---|---|---|
|[逐帧初值](room-serial.json)|31.148|57.192|106.196|1.901°|59.54 / [58.32](room-serial-summary.json)|
|[仅关键帧初值](kf-serial.json)|38.854|76.266|93.541|2.511°|60.13 / [58.60](kf-serial-summary.json)|

## 首次定位后更新运动估计

使用同一读出时间假设和单线程 Ceres，另加 `--dense-readout`。用临时定位估计关键帧前后的速度，再从原始观测重建。表中时间包括两次非关键帧定位，测量时多任务并发。点击各行查看完整评分、逐帧记录和重建统计。

|输入|已解 / 输入|位置 RMSE mm|P95 mm|最大 mm|旋转 RMSE|耗时 s|
|---|---|---|---|---|---|---|
|[逐帧初值](room-dense.json)|[1362/1362](room-dense.csv.gz)|27.014|48.934|86.250|1.897°|[84.57](room-dense-summary.json)|
|[仅关键帧初值](kf-dense.json)|[1362/1362](kf-dense.csv.gz)|35.240|68.038|94.256|2.428°|[84.88](kf-dense-summary.json)|
|[xyz](xyz-dense.json)|[798/798](xyz-dense.csv.gz)|5.792|10.927|27.117|1.558°|[55.61](xyz-dense-summary.json)|
|[desk](desk-dense.json)|[613/613](desk-dense.csv.gz)|9.292|17.160|30.669|1.699°|[42.07](desk-dense-summary.json)|

两组 fr1_room 对比单线程首次结果，RMSE 分别下降约 13% 和 9%。仅关键帧组峰值从 93.54 升至 94.26 mm。xyz 和 desk 对比早先六线程结果时，RMSE 下降但峰值分别升至 27.12 和 30.67 mm，线程配置也有差异。xyz 优化中有 Cholesky 分解失败的试探步，末轮收敛。该选项增加计算量，仍默认关闭。

## 从原始观测估计读出时间

上一节相同输入和单线程参数，加 `--estimate-readout`。两种初值均复用原始轨迹和完整的前一轮定位流程。只在接受估计后缩小最后一组三轮 BA 的 Huber 尺度，并在轮次之间清除塌缩点。真值只用于评分。点击序列、覆盖数和时间可分别查看评分、逐帧误差和运行统计。

|输入|已解 / 输入|估计 ms|原 → 新 RMSE mm|P95 mm|最大 mm|旋转 RMSE|缓存后 s|
|---|---|---|---|---|---|---|---|
|[逐帧初值](room-estimated.json)|[1362/1362](room-estimated.csv.gz)|21.561|27.014 → 21.743|39.138|58.181|1.957°|[84.33](room-estimated-summary.json)|
|[仅关键帧初值](kf-estimated.json)|[1362/1362](kf-estimated.csv.gz)|21.386|35.240 → 24.554|44.919|62.507|2.077°|[85.62](kf-estimated-summary.json)|
|[xyz](xyz-estimated.json)|[798/798](xyz-estimated.csv.gz)|22.615|5.792 → 5.181|9.628|24.753|1.542°|[53.68](xyz-estimated-summary.json)|
|[desk](desk-estimated.json)|[613/613](desk-estimated.csv.gz)|22.177|9.292 → 7.991|14.416|27.052|1.577°|[41.63](desk-estimated-summary.json)|

这一轮中，fr1_room 超过 50 mm 的帧数从 64 和 157 降至 5 和 25。5 s 相对位置 RMSE 从 48.10 和 49.89 降至 41.11 和 41.84 mm。逐帧组旋转 RMSE 从 1.897° 升至 1.957°。表中单次更新使用 `--estimate-readout 1`，首次实验统计文件的 readout_estimate 字段对应最终接口 readout_estimates 数组的首项。实验只使用一种读出时间初值，未验证其他初值下的稳定性。详见[开发对照与方法](../../journal/2026-12-30-video-readout.md#第三步从同名点估计读出时间)。

## 第二次读出时间更新

基于首次更新后的地图再执行逐帧定位、时间估计和三轮 BA。以下与固定 16.67 ms 的单线程逐帧速度方案比较，所有结果都使用相同的窗口缓存。单位、真值覆盖范围与前表相同。

|输入|已解 / 输入|估计 ms|原 → 新 RMSE mm|P95 mm|最大 mm|旋转 RMSE|缓存后 s|
|---|---|---|---|---|---|---|---|
|[逐帧初值](room-twice.json)|[1362/1362](room-twice.csv.gz)|24.134|27.014 → 19.612|34.620|57.863|1.956°|[112.04](room-twice-summary.json)|
|[仅关键帧初值](kf-twice.json)|[1362/1362](kf-twice.csv.gz)|24.016|35.240 → 19.610|35.400|55.908|1.971°|[113.96](kf-twice-summary.json)|
|[xyz](xyz-twice.json)|[798/798](xyz-twice.csv.gz)|24.969|5.792 → 5.211|9.909|24.688|1.540°|[71.31](xyz-twice-summary.json)|
|[desk](desk-twice.json)|[613/613](desk-twice.csv.gz)|25.121|9.292 → 7.886|13.923|27.596|1.526°|[54.85](desk-twice-summary.json)|

两组 fr1_room 的超 50 mm 帧数由 64 和 157 降至 4 和 7，5 s 相对位置 RMSE 分别为 39.23 和 38.65 mm。缓存后耗时增加约 28 秒。逐帧组旋转 RMSE 较固定时间高约 0.06°。xyz 第二轮比第一轮位置 RMSE 高 0.030 mm，desk 第二轮比第一轮峰值高 0.544 mm。追求速度时可只做一次更新。两组 fr1_room 共用同一段视频，不能作为独立留出集。表中 19.612、19.610、5.211 和 7.886 mm 依赖 `--serial-ba --dense-readout --readout-ms 16.67 --estimate-readout 2`，不是默认结果。六线程仅关键帧复跑曾到 55.035 mm。原始位姿归档为[逐帧组](room-twice-poses.json.gz)、[仅关键帧组](kf-twice-poses.json.gz)、[xyz](xyz-twice-poses.json.gz)和 [desk](desk-twice-poses.json.gz)。
