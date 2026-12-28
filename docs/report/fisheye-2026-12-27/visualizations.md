# 2026-12-27 鱼眼重建实验可视化

[返回本日技术报告索引](README.md)。第一部分的图片由 [data/plot_results.py](data/plot_results.py) 根据归档的逐影像误差生成。room1、room2 的组合方案从原直接匹配结果重放，room4、room6 的组合方案为端到端运行。

## 最终重新注册与高精度优化

### 位置误差和旋转误差随时间的变化

![位置误差和旋转误差随时间的变化](../../assets/fisheye-2026-12-27/01-pose-errors-over-time.png)

### 位置误差的空间分布

每个点位于动捕记录的相机位置，颜色表示该影像的位置误差。左右两列使用相同色标。

![位置误差的空间分布](../../assets/fisheye-2026-12-27/02-spatial-errors.png)

### room2 消融实验和 room4 重新注册

![room2 消融实验和 room4 重新注册](../../assets/fisheye-2026-12-27/03-ablation-and-room4-reregistration.png)

### 耗时和内存

![耗时和内存](../../assets/fisheye-2026-12-27/04-time-and-memory.png)

### 动捕一致性分类

纵轴从 85% 开始，以显示各类观测比例的变化。定义见 [精度评估口径](evaluation.md)。

![动捕一致性分类](../../assets/fisheye-2026-12-27/05-mocap-consistency.png)

## 诊断实验的已有图片

以下图片保留原位置，详细分析见对应报告。

### [room2 预建轨迹重建：大误差、观测删除与 BA 采样](../fisheye-room2/room2-prebuilt-error-analysis.md)

**完整重建的误差、观测数与删除次数**

![完整重建的误差、观测数与删除次数](../../assets/fisheye-room2/room2-prebuilt-error/01-final-errors-and-observations.png)

**误差的空间分布与前 16 秒偏移**

![误差的空间分布与前 16 秒偏移](../../assets/fisheye-room2/room2-prebuilt-error/02-spatial-distribution.png)

**注册、局部 BA 与全局 BA 过程中的变化**

![注册、局部 BA 与全局 BA 过程中的变化](../../assets/fisheye-room2/room2-prebuilt-error/03-registration-and-ba-timeline.png)

**BA 采样比例及对各区域影像的影响**

![BA 采样比例及对各区域影像的影响](../../assets/fisheye-room2/room2-prebuilt-error/04-ba-sampling-distribution.png)

**最终未保留观测的几何一致性**

![最终未保留观测的几何一致性](../../assets/fisheye-room2/room2-prebuilt-error/05-missing-observations-consistency.png)


### [room2 预建轨迹重建：大误差原因对照实验](../fisheye-room2/room2-error-cause-experiments.md)

**大误差原因实验**

![大误差原因实验](../../journal/2026-12-27-room2-error-cause-experiments.md)

**采集时间、注册顺序与相机重合**

![采集时间、注册顺序与相机重合](../../assets/fisheye-room2/room2-error-cause/01-capture-time-registration-and-collapse.png)

**推迟注册实验**

![推迟注册实验](../../assets/fisheye-room2/room2-error-cause/07-deferred-registration.png)

**几何验证阈值与重建误差**

![几何验证阈值与重建误差](../../assets/fisheye-room2/room2-error-cause/05-geometry-threshold-reconstruction.png)

**匹配质量与各对照实验**

![匹配质量与各对照实验](../../assets/fisheye-room2/room2-error-cause/06-geometry-matches-and-control-runs.png)

**最终观测、分布与残差**

![最终观测、分布与残差](../../assets/fisheye-room2/room2-error-cause/02-final-observations-distribution-residuals.png)

**各阶段误差、观测与三维点距离**

![各阶段误差、观测与三维点距离](../../assets/fisheye-room2/room2-error-cause/03-stage-errors-observations-depth.png)

**离线重新注册结果**

![离线重新注册结果](../../assets/fisheye-room2/room2-error-cause/04-offline-reregistration.png)


### [TUM-VI room2 精度分析与改进方案](../fisheye-room2/room2-accuracy-analysis.md)

**对齐后的轨迹**

![对齐后的轨迹](../../assets/fisheye-room2/room2-accuracy/01-aligned-trajectories.png)

**随时间变化的误差**

![随时间变化的误差](../../assets/fisheye-room2/room2-accuracy/02-error-over-time.png)

**开头偏置与局部跳变**

![开头偏置与局部跳变](../../assets/fisheye-room2/room2-accuracy/03-initial-offset-and-jumps.png)

**动捕缺口与时间范围**

![动捕缺口与时间范围](../../assets/fisheye-room2/room2-accuracy/04-mocap-gaps-and-boundary.png)

**room1 与 room2 对比**

![room1 与 room2 对比](../../assets/fisheye-room2/room2-accuracy/05-room1-room2-comparison.png)

**时间同步与重新定位**

![时间同步与重新定位](../../assets/fisheye-room2/room2-accuracy/06-time-mocap-relocalization.png)

**代表性相机影像**

![代表性相机影像](../../assets/fisheye-room2/room2-accuracy/07-representative-images.png)

**后段误差的空间分布与 BA 过滤**

![后段误差的空间分布与 BA 过滤](../../assets/fisheye-room2/room2-accuracy/08-spatial-errors-and-ba-filtering.png)
