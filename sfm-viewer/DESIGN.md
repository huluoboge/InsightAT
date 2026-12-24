# sfm-viewer 设计

> 现行系统级设计见 [`docs/design/`](../docs/design/README.md)。下文是查看器模块笔记。用户操作说明见 [`help/viewer.html`](help/viewer.html) 与 [`help/viewer.zh.html`](help/viewer.zh.html)。

## 目标

- 独立桌面程序：打开 COLMAP sparse（`cameras/images/points3D` 的 `.txt` 或 `.bin`），渲染 **3D tracks（点云）+ 相机视锥**。
- 作为连接点 / 控制点编辑器：查看、刺点、增删改、保存与另存。
- 可被 SfM GUI 一键打开。
- 与产品方向一致：Node / Electron + WebGL（Three.js）。求解不在 Viewer 进程内完成。

## 架构

```
sfm-viewer/
  src/main.js               # argv 协议、工程、CLI 调用、IPC、Help
  src/preload.js
  src/index.html + renderer # Three.js 场景
  src/editor.js             # 主窗口工程摘要与全局对齐/BA
  src/gcp_editor.*          # 独立控制点编辑窗口：导入、刺点、单点求解
  src/track_gallery.*       # 独立 track 观测窗口
  src/lib/colmap_loader.js  # Node 侧解析 txt/bin
  src/lib/camera_project.js # 投影与残差
  src/lib/edit_session.js   # Viewer 工程 JSON 读写与 GCP 导入
  help/viewer.html          # 随 Viewer 打包的英文用户说明
  help/viewer.zh.html       # 随 Viewer 打包的中文用户说明

sfm-gui/
  viewReconstruction → spawn isat_sfm_viewer --work --images --cli-dir <sparse>
```

## 数据流

1. 主进程读取 sparse 目录或 `*.iat_view.json`；旧版 `*.isat_edit.json` 仍可打开。
2. 解析为紧凑点云与相机；track 按需懒读。
3. 编辑状态写入 Viewer 工程。源 COLMAP 保持只读。
4. 主视图负责查看、拾取和显示筛选，同时显示 tracks 与控制点三维标记。选中控制点会打开独立编辑窗口，布局接近 track gallery。主窗口只保留选择摘要；工程保存、影像目录和全局 Align / BA 放在默认折叠的 Project 区。
5. 导入 CSV / `project.iat`、新建和编辑控制点都在编辑窗口完成。选中已有观测的控制点后自动做深度/投影辅助并列出候选影像；刺点后自动调用 `isat_edit assist|triangulate|refine`。无观测时分页浏览影像以便第一次刺点。
6. Help 按系统语言打开本地 `help/viewer.html` 或 `help/viewer.zh.html`，页面内可切换语言。同一份说明也发布在 `docs/help/`。

## 量测符号

- 连接点实测：`×`
- 预测引导：`+`
- 控制点：小三角 + 中心点，固定屏幕尺寸
- 检查点：倒置小三角 + 中心点

一次刺点后，用邻近点云估计深度，投影到其他影像并列出候选。已有观测的控制点打开编辑窗口后也会自动刷新候选影像。

## 坐标

COLMAP CV 相机轴在画视锥前左乘 `diag(1,-1,-1)`，光心不变；点云保持 COLMAP 世界坐标。投影使用加载时保留的相机模型与畸变参数。

## 启动

```bash
# 开发
cd sfm-viewer && npm install && npm start -- /path/to/sparse/0
cd sfm-viewer && npm start -- --images /path/to/images --cli-dir /path/to/build --project recon.iat_view.json /path/to/sparse/0
```
