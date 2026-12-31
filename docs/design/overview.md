# 系统概览

InsightAT 是一套 C++17 + CUDA 的摄影测量稀疏重建系统。用户给出影像目录，系统自动完成特征、匹配、几何验证、轨迹构建和增量 SfM，输出相机位姿与稀疏点云。空中三角测量是它的一个应用场景。

## 目标

1. **用户侧简单**：默认路径尽量不要求选择检索算法、匹配器或大量阈值。
2. **文件作为阶段边界**：每个算法阶段是独立 CLI，输入输出都是文件。
3. **任务可复现**：一次重建从冻结的任务快照读取图像清单和内参。
4. **单机先做稳**：当前版本提供完整的单机增量式 SfM 基座。
5. **为更大规模留接口**：CLI、IDC 和任务快照可以继续支撑后续分块与调度，但这些能力尚未实现。

## 当前形态

```text
用户 / Electron GUI / Agent
        │
        ▼
   isat 发现与查询，或 isat_sfm 驱动器
        │  按阶段启动同目录 isat_* 子进程
        ▼
 create → extract → match → tracks → seed_eval → incremental_sfm → undistort(可选)
        │
        ▼
 工作目录中的 JSON / IDC / 稀疏模型
```

- 产品界面是 Electron：`sfm-gui/` 负责项目与任务工作流，`sfm-viewer/` 查看 COLMAP 稀疏成果，并编辑连接点与控制点。
- 求解模块不依赖桌面 UI，也不依赖 `src/database/`。求解器读取的是任务快照导出的 JSON 清单和 IDC 产物。
- Linux 发布一个集成 AppImage；Windows 发布一个集成 zip。两者都包含 GUI、Viewer 和 CLI。构建入口是 `./build.sh` 与 `.\build.ps1`。

## 分层

| 层 | 位置 | 职责 |
|----|------|------|
| 界面 | `sfm-gui/`、`sfm-viewer/` | 创建任务、调用 CLI、跟踪日志、查看结果 |
| 驱动器 | `src/cli/isat_sfm.cpp` | 编排阶段、转发参数、记录耗时；不实现算法 |
| 阶段 CLI | `src/cli/` | 提取、候选对、匹配、几何、轨迹、种子评估、增量 SfM |
| 算法模块 | `src/algorithm/modules/` | 具体算法；只依赖最小内参结构和普通容器 |
| 数据与导出 | `src/algorithm/io/`、`src/algorithm/export/` | IDC、EXIF、COLMAP 导出 |
| 项目数据 | `src/database/` | `Project` / `ImageGroup` / `ATTask` / `CameraModel` 与 Cereal 序列化 |

## 当前边界

当前能力是单机、单任务稀疏重建，以及 Electron 工作流。默认求解链路之外的能力见 [roadmap.md](roadmap.md)，包括分块合并、Sim3、位姿图、跨机调度，以及把 GNSS / IMU / GCP 作为默认约束。

版本与基准数字见 [现状看板](../TECHNICAL_STATUS.md)。设计动机与算法取舍见 [技术报告](../report/report.md)。
