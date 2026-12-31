# 单目视频与同步 Rig 的离线 IMU 融合

已有视觉项目上可选轨迹优化或像素级紧耦合 BA。使用 Python 3.9+、NumPy、OpenCV 和原生 Ceres 辅助程序。惯性阶段只用 CPU。视觉阶段沿用项目已有构建和 GPU 要求。

```bash
cmake --build build -j4
build/isat catalog
# 单目。完成 video_sfm 或统一地图，需有 video/poses.json。
python3 scripts/imu_fusion.py -w mono --imu imu.csv --video-calibration rigs.json --slot cam0
# 同步双目。也可以用 --captures 代替 --videos。
build/isat_sfm --rig rigs.json --videos videos.csv -w stereo
build/isat_sfm -w stereo --steps rig_sfm
python3 scripts/imu_fusion.py -w stereo --imu imu.csv
```

## 数据与坐标

- 输入一套 [Rig 标定](rig.md)，一台 IMU。单目也使用同一格式提供外参，默认参考槽。以实际视频对应的槽位为准。标定须与视觉项目一致。脚本不会根据相机型号猜测安装方向。旧标定缺少 imus 时仅接受 body_frame 为 imu0，按 IMU 与主体重合处理。转换器 benchmarks/rig/tumvi.py 输出显式单位安装。
- CSV 每行依次为整数纳秒、三轴角速度 rad/s、三轴比力 m/s²，逗号分隔，注释或表头以 # 开始。静止加速度模长应约为 9.81。按 IMU 本地坐标输入，需预先校正单位、轴向和传感器内参。例子可直接用 TUM-VI 的 mav0/imu0/data.csv。
- 时间按 t_visual_ns = t_imu_ns + offset_ns 关联，默认零，CLI 参数为 --offset-ns。若单目视频首帧 PTS 为 0，IMU 时钟对应首帧为 1000000000 ns，传 --offset-ns -1000000000。单目沿用帧记录的双精度秒，绝对纪元可能有亚微秒舍入。Rig 使用 captures.csv 中实际时间，不把组编号当时间。各相机须已同步，不估读出或时钟漂移。
- 只处理单次连续采集、单张地图和已解视觉帧。Rig 读取 rig/body_poses.json，要求米制，组内时间相同。多地图、异步设备、只有无序照片、关键帧地图缺少逐帧轨迹时不适用。若旧 --videos 项目图片索引为空，用新版本重新导入空工作区。

## 相机与 IMU 时间差

可在两种模式附加 --estimate-offset。每个项目仅估一个常量，--offset-ns 作为粗对时。对所有候选取共同覆盖的视觉帧，利用间隔两个已解帧的相对旋转，与 IMU 累积旋转的差计算等效角速度误差。分量中位数消去近似常量陀螺偏置，使用对数损失搜索 ±20 ms，三轮步长为 2、0.2、0.02 ms。少于 30 个有效时刻、解距边界不足约 2 ms、相邻 ±2 ms 代价对比不足时拒绝。搜索分辨率不代表估计精度。估计值在预积分前应用，BA 中固定。输出 offset_ns 为总时差，clock_correction_ns 为自动修正量。时钟漂移、分段跳时、相机间不同步和逐行曝光需要另外处理。

## 求解与拒绝条件

保持世界到相机或主体的 R、世界坐标中心 C。内部 Q 从 IMU 指向世界。IMU 位置为尺度乘视觉中心加 Q 旋转后的杆臂，杆臂在 IMU 坐标内由视觉中心指向 IMU。尺度只作用于视觉坐标。双目保持尺度 1。

线性插值帧端点，以中点角速度及比力预积分。在相邻视觉旋转与角速度积分差上取中位数初始化陀螺偏置。约 0.25 s 窗的割线速度差消去初速，迭代降权估计重力与单目尺度。Ceres 用 Huber 损失联合拟合整段姿态、位置、速度、重力、常量双偏置和单目尺度。视觉标准差取 3 mrad、5 mm，角速度与加速度噪声密度权重分别取 0.003 和 0.04，位置速度残差去相关。陀螺偏置修正对旋转用一阶近似，加速度偏置对速度与位移用积分雅可比。固定经验权重尚未覆盖不同等级惯导。

时间须严格递增，IMU 须覆盖已解帧，样本间隔不能超过中位周期三倍或 50 ms。视觉至少十帧且能形成五个初始化窗口，间隔最多 0.5 s。单目加速度变化不足、明显陀螺不符、重力异常、偏置过大、求解未收敛或单目尺度触及初值 ±30% 边界都会失败。门限只能检测部分异常，低动态、低纹理、振动、时钟漂移仍需独立检查。

## 紧耦合 BA

```bash
# 接续上面的建图，已有视觉项目不需要先写出松耦合轨迹
python3 scripts/imu_fusion.py -w mono --imu imu.csv --video-calibration rigs.json --tight --estimate-offset
python3 scripts/imu_fusion.py -w stereo --imu imu.csv --tight --estimate-offset
```

- 默认不加 --tight，保留原轨迹求解。紧耦合以松耦合内存解为初值。普通视频使用 incremental_sfm/colmap/sparse/0，复用逐帧定位的有效区域与每帧最多 700 个点的确定性采样。统一地图读工作目录 model.npz，双目读 rig/model.npz。索引按帧或组身份关联，去掉过滤后不足两个观测的点。仅支持全局快门，标定中的 readout_ms、offset_ms 必须为零或省略。
- 一个 Ceres 问题中联合优化每帧 IMU 姿态、位置、速度、陀螺与加速度偏置、世界重力和共享地标。固定首个 IMU 位姿消除全局自由度。采用 SPARSE_SCHUR 先消去点，CPU 6 线程。原像素 Brown 或等距鱼眼投影，标准差 0.6 px，Cauchy 核尺度 1.5 个标准差。无像素因子的帧保留视觉位姿约束，单目该约束共用一个待估尺度。有像素的帧不再叠加视觉位姿先验。
- 每条惯性边用起点偏置修正旋转、速度和位移，采用中点积分的一阶偏置雅可比。相邻偏置差按随机游走密度乘时长平方根归一化。默认陀螺和比力噪声密度 0.001、0.015，随机游走密度 0.00004、0.002。可用 --noise 指定 Kalibr 或 EuRoC 格式的 YAML，需要 PyYAML，依次读取 gyroscope_noise_density、accelerometer_noise_density、gyroscope_random_walk 和 accelerometer_random_walk。静态标定噪声未必适合运动数据。默认固定惯性内参，不建模传感器饱和。
- 可选 --max-stereo-range-m 以初始三维点到同组参考光心的欧氏距离筛选副相机观测。参考相机的所有距离都保留。过滤后至少三组仍需有副相机观测。输出 rejected_secondary 记录被过滤的数量。室内近距有时能减少远点小视差的系统影响，室外或弱基线场景可能损失尺度信息。默认不筛选。
- 默认固定标定。--refine-stereo 只对紧耦合双目允许副相机旋转微调，角轴增量左乘原主体到副相机旋转，零均值先验标准差 0.001 rad，模长超过 0.005 rad 拒绝。保持基线和相机中心不变。结果写入 secondary_rotation_rad，不修改标定。验证中该选项可能降低米制精度。
- 紧耦合成功写入 imu/joint.json，沿用原帧身份和坐标约定。每帧增加 gyro_bias_rad_s、accel_bias_m_s2，summary 中给出均值。xyz 为米制世界坐标，point_ids 与其一一对应，分别引用原 NPZ 的行号或 COLMAP 的点 ID。summary.scale 是新旧轨迹去中心后的均方根半径比，seed_scale 为初始松耦合尺度，不能据此直接缩放原地图替代优化结果。pixels、points、localized_priors、iterations 和代价用于诊断。保留视觉工作区与已有松耦合结果。

## 默认轨迹模式输出

成功后原子替换 work/imu/poses.json，两种模式失败均保留上次成功文件，调用方须检查退出码。frame 为 camera 或 body，poses 保留对应视觉帧或组的身份，C 为米，R 行主序，timestamp_ns 在视觉时钟上，imu_velocity_m_s 为世界系 IMU 速度。summary 提供尺度、重力、偏置、已解数量及耗时。原始视觉模型、点云、位姿和 result.json 不变。默认输出为轨迹级松耦合结果，未更新地图点或像素观测，也不补未解帧。不能直接把新位姿与原单目点云混用。

[计划](../todo/imu.md) · [公开数据实验与精度限制](../journal/2026-12-31-imu.md)

[紧耦合计划](../todo/imu-tight.md) · [TUM-VI 与 EuRoC 紧耦合评测](../journal/2027-01-01-imu-tight.md)

## 紧耦合的可选标定与观测权重

以下开关独立，均要求紧耦合。默认沿用固定增益、等权像素和 BA 内固定时差。验证目的和适用边界见[泛化计划](../todo/imu-generalization.md)和[跨场景消融](../journal/2027-01-01-imu-generalization.md)。

```bash
python3 scripts/imu_fusion.py -w mono --imu imu.csv --video-calibration rigs.json --tight --joint-clock --estimate-accel-gain
python3 scripts/imu_fusion.py -w stereo --imu imu.csv --tight --joint-clock --estimate-accel-gain --adaptive-stereo
```

- `--joint-clock` 包含上述旋转粗搜索。以其结果为预积分线性化点，BA 全序列共享一个秒单位的修正量。加到 IMU 时间戳等效于积分两端同时提前。用去除初始偏置的角速度 ω、原始比力 f 和区间长度 h，右旋转切向导数为 Rᵀω₀ − ω₁，速度导数为 ω₀ × Δv + f₀ − Rf₁，位置导数为 ω₀ × Δp + hf₀ − Δv。只保留一阶项，不重积分。搜索半径取 2 ms 和半个采样周期中较小者，并受实际数据覆盖约束。可行区间小于 0.1 ms 时拒绝。ba_clock_ns 是 BA 增量，offset_ns 和 clock_correction_ns 已包含该增量。clock_at_boundary 为真说明受限，不能视作完成标定。
- `--estimate-accel-gain` 使用三轴共享的乘性校正，输出 accel_gain 乘原始比力，再减加速度偏置。速度和位置均在单位增益处线性化，忽略与偏置和时差的二阶交叉项。先验 1 ± 0.01，范围 0.97 至 1.03，重力模长先验为 9.81 ± 0.01 m/s²。tilt_excitation 是各帧机体系单位重力方向分量标准差的二范数，≤ 0.1 时固定单位增益并输出 gain_enabled=false。此项只能排除明显的退化运动，无法证明增益可观。gain_at_boundary 提醒检查原始标定。单目未知尺度尤其容易吸收误差，已校准的设备建议保持关闭。
- `--adaptive-stereo` 只用于同步双目，和硬距离截断互斥。按帧、地标配对原始像素，按各自 Brown 或鱼眼内参反投影，旋转至 IMU 系。参考光线与基线确定极平面。视差为平面内有符号视差角正弦的非负部分，误差为副相机光线在平面法向的投影。二者用两路角噪声的平方和开根归一化，单路取 0.6 px 除以较小焦距。归一化量 d、e 产生固定权重 max(10⁻⁶, d²/(1+d²)/(1+e²))，乘副相机整项 Cauchy 损失。没有匹配的观测及参考观测保持单位权重。完全没有配对或退化基线则拒绝。summary.stereo 给出配对数、未配对副相机观测数、平均权重及 10%、50%、90% 分位数。极线方向的系统匹配偏差仍可能存在。
- `benchmarks/video/imu_truth.py` 同时报告原评测位置和 fused_body_metric。后者对单目使用数据集 cam0 外参旋转和杆臂换算到 IMU 原点。评测假定双目主体为 IMU 原点。时差自标定不会移动真值评分时间戳。
