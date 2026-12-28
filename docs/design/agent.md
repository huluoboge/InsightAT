# Agent 原生接口

本文件描述当前代码已经落地的 Agent 接口。Agent 通过路径、参数和结构化数据操作软件，不打开窗口、不点击按钮、不读取屏幕像素。

## 原则

1. **无屏幕操作。** 输入是路径、参数和 JSON；输出是 `ISAT_EVENT`、产物文件和退出码。
2. **软件自描述。** 先运行 `isat catalog` / `isat describe <tool>`，再决定调用哪条命令。
3. **一份能力，两个客户端。** GUI 和 Viewer 给人用；Agent 用同一套 CLI 和工作目录文件。
4. **先查询，再执行。** 用 `inspect-dataset`、`inspect-work`、`inspect-result` 判断数据、进度和结果。
5. **文件是阶段边界。** 每个算法是独立 CLI，状态写在工作目录。
6. **机器通道稳定。** 真正执行任务时，stdout 只出 `ISAT_EVENT` 行；日志走 stderr。`--help` 仍是给人看的 stdout 文本。
7. **默认可跑。** `isat_sfm -i DIR -w DIR` 仍是默认重建路径。
8. **新功能同时交付 Agent 面。** 没有自描述、结构化输出和查询方式的公开能力，不算完成。

控制点刺点如果以后给 Agent 用，提交的是影像上的 `(image_id, u, v)`，不是 Viewer 屏幕坐标。

## 入口

构建后，在 CLI 目录找到 `isat`：

```bash
isat --help
isat --version
isat catalog
isat describe isat_sfm
isat inspect-dataset --input /data/images
isat inspect-work --work /data/work
isat inspect-result --work /data/work
isat_sfm -i /data/images -w /data/work
```

`catalog`、`describe` 和三个 `inspect-*` 的 stdout 是 `ISAT_EVENT` 行。事件形状是 `{"type","ok","data"}`，失败时带 `error` 和稳定 `code`。

退出码：

| 码 | 含义 |
|----|------|
| 0 | 成功 |
| 1 | 运行失败，或查询发现产物缺失 |
| 2 | 用法或参数错误 |

## 默认重建怎么验收

1. `isat inspect-dataset --input DIR`：确认影像数量和可疑空文件。
2. `isat_sfm -i DIR -w WORK`：跑默认流水线。失败时会发 `pipeline.end` 且 `ok:false`。
3. `isat inspect-result --work WORK`：读取 `images_all.json` 作为分母，结合 `poses.json` 或 COLMAP `.bin`/`.txt` 统计注册数、注册率、未注册影像、稀疏点数、模型路径和耗时。

不要把打开 Viewer 当作验收步骤。Viewer 的 `--help` 只给人看。

## 工作目录里的权威文件

- `project.iat`
- 任务快照与 `images_all.json`
- `incremental_sfm/`
- `logs/run_*/events.ndjson`
- `isat_pipeline_options.json`：GUI 写入的 `fix_intrinsics` 等求解选项

`insightat-simple-project.json` 仍可保存界面偏好。仅有 `project.iat` 的工作目录，GUI 也能打开。

`isat_sfm --dry-run` 只检查输入并报告将运行的阶段和产物路径。`isat_sfm --rebuild` 或 `--clean-from features|matching|sfm` 按与 GUI 相同的规则清理旧产物。`--params job.json` 可提供 `input`、`work`、`steps`、`existing_task`、`undistort`、`fix_intrinsics`、`rebuild`、`dry_run`。

## 已知内参重建与后处理

```bash
isat camera-schema
isat inspect-dataset --input /data/images
isat validate-camera --input /data/images --camera cameras.json
isat_sfm -i /data/images -w /data/work --camera cameras.json --dry-run
isat_sfm -i /data/images -w /data/work --camera cameras.json
isat inspect-result --work /data/work --images unregistered --limit 100 --offset 0
```

`isat catalog` 和 `isat describe isat_sfm` 返回策略、相机模型能力和同目录 `isat_sfm` 注册的全部参数。
`inspect-dataset` 返回影像分组和分辨率。`inspect-work` 返回实际策略、相机来源、检查点和可续跑阶段，
并支持按需轨迹模式的输出目录。`inspect-result` 返回最终相机、实际后端、后处理状态和警告；
`--images all|registered|unregistered|flagged` 配合 `--limit`、`--offset` 分页读取影像。
`isat_project inspect` 返回完整相机参数，畸变使用 OpenCV 约定。

完整格式见 [重建策略与已知内参输入](pipeline-strategies.md)。

## 本层先不做

- 不把 Viewer 做成远程桌面
- 不先做 MCP 服务
- 不要求 Agent 打开 GUI 或 Viewer
