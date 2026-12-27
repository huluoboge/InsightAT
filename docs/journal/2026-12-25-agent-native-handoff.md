# InsightAT Agent 原生适配交接

> 状态：已确认方案，代码尚未实现。  
> 读者：接手实现的开发者或 Agent。先读本文，再改代码。  
> 现行已落地行为仍以 [`docs/design/`](../design/README.md) 为准。本文描述的是本分支要做成的目标，不是当前 `main` 已经具备的能力。

用户已确认：开始实现，并按完整计划持续推进。`--help` 保持给人看；Agent 发现只走机器目录。

## 1. 任务

从 `origin/main` 把 InsightAT 做成 Agent 可发现、可查询、可执行的软件。

核心要求：

- Agent 不靠看屏幕操作。
- Agent 拿到软件后自己查询用法。
- 给定数据就能处理。
- 先定原则，再定开发框架，然后让整个软件原生适配 Agent 输入输出。
- 交互以 Agent 为第一位，或 Agent 与人同等重要。
- 以后任意 Agent 按同一套规范就能自动使用。

用户明确表示：最不想让 Agent 像人一样看屏幕。希望 Agent 自己查询软件，给定数据就能处理。

刺点如果以后做：Agent 对**影像文件**做视觉理解，再提交 `(image_id, u, v)`。那是数据，不是看 Viewer 屏幕。

## 2. 工作区

本交接写在独立 worktree，不要改另外两个目录：

| 用途 | 路径 | 分支 |
|------|------|------|
| 本任务 | `/home/jones/Git/01jones/insight-at/feat-agent-native/InsightAT` | `feat/agent-native` |
| Viewer 连接点/控制点编辑 | `/home/jones/Git/01jones/insight-at/feat-viewer-point-editor/InsightAT` | `feat/viewer-point-editor` |
| 现有 main | `/home/jones/Git/01jones/insight-at/main/InsightAT` | `main` |

- 基线：`origin/main`，提交 `0c24925`，产品版本 `0.3.3`。
- 本分支的 Viewer 范围是 **main 上的查看器**。`main` 目前没有 `isat_edit`。
- 连接点/控制点编辑留在 `feat/viewer-point-editor`。编辑类无头接口等该功能合入后，再接同一套契约。
- 不要写 benchmark 数据目录。
- 用户没有明确要求时，不要 commit / push。

仓库：`git@github.com:huluoboge/InsightAT.git`

## 3. 已确认的选择

1. `--help` 保持 stdout 人类文本。Agent 不解析 `--help`，只使用 `isat catalog` / `isat describe`。
2. 按完整计划推进：原则文档、catalog、事件契约、inspect 查询、GUI 状态对齐、Viewer `--help`。
3. 先不要做 MCP 服务。MCP 是后续入口，不是第二套管线。

## 4. 现状

`main` 已经能让 Agent 跑通空三：

```bash
isat_sfm -i /data/images -w /data/work
```

然后读工作目录和 `ISAT_EVENT`。这还不是“软件自己会说明、会查询、会处理”。

已有、应复用的机器接口：

- 退出码 `0` 成功，非零失败。
- 日志走 stderr。
- 运行期 stdout 约定为 `ISAT_EVENT ` 加单行 JSON。
- `isat_sfm` 写 `<work>/logs/run_*/events.ndjson`。
- 阶段之间靠文件交接。
- GUI 已通过子进程调用 CLI。

主要缺口：

- 没有统一发现入口 `isat`。
- `isat_project --help` 失败；无参数时才打印子命令。
- 查询靠猜文件：注册率、未注册影像、轨迹、位姿没有一等公民 CLI。
- 默认 COLMAP 成果是 `.bin`。
- `isat_project inspect` / `ls` 输出裸 JSON，不是 `ISAT_EVENT`。
- `isat_incremental_sfm`、`isat_undistort`、`isat_retrieval_match` 不发完成事件。
- 退出码 `1` / `2` 混用。
- `isat_sfm` 失败通常不发 `pipeline.end ok:false`。
- GUI sidecar 承载了求解相关状态：
  - `<work>/insightat-simple-project.json`：GUI Open 的入口。
  - `<work>/insightat-pipeline-status.json`
  - `fixIntrinsics` 只在 sidecar，不在 `project.iat`。
- 仅有 `project.iat` 的目录，GUI 打不开。
- Viewer 能命令行打开，但没有 `--help`。
- 人眼能看的 track / 残差 / 位姿没有查询 CLI。

GUI 打开项目只读 sidecar，不把 `project.iat` 当入口。Continue / Rebuild 的阶段清理由 GUI 自己做，`isat_sfm --steps` 不会替你清旧产物。Agent 跑完的工作目录若要给人用 GUI 接着打开，这些状态必须对齐。

历史材料：

- [`2026-03-07-cli-agent-todo.md`](2026-03-07-cli-agent-todo.md)：JSON 接口、schema、dry-run、退出码、JSON 参数、日志分流。
- 远程分支 `origin/docs/mcp-roadmap` 的 `docs/roadmap/mcp.md`：MCP 调用现有 CLI；首版工具是 `inspect_dataset` / `start_sfm` / `get_job` / `get_result`。
- 现行设计以 [`docs/design/`](../design/README.md) 为准，尤其是 [`pipeline.md`](../design/pipeline.md)、[`data.md`](../design/data.md)、[`runtime.md`](../design/runtime.md)、[`conventions.md`](../design/conventions.md)、[`idea.md`](../design/idea.md)。

## 5. 原则

实现开始后，把这些原则写入现行设计 `docs/design/agent.md`，并作为以后改功能的验收条件。

1. **无屏幕操作。** Agent 输入是路径、参数和结构化数据；输出是事件、JSON 和产物文件。三维窗口、按钮、像素点击都不是 Agent 接口。
2. **软件自描述。** Agent 先问软件有哪些能力、参数、输入输出、成败形态。不靠读源码或扒 HTML Help。
3. **一份能力，两个客户端。** 人用 GUI/Viewer，Agent 用 CLI/目录。两边调用同一套操作，读写同一份权威文件。界面可以更好看，但不能成为唯一入口。
4. **先查询，再决策，再执行。** 给数据之后，Agent 应能问清：数据是否可用、任务是否在跑、结果是否合格、失败卡在哪一阶段。
5. **文件是阶段边界。** 每个算法是独立 CLI，状态落在工作目录。Agent 编排文件和命令，不进入进程内全局对象。
6. **机器通道稳定。** 真正执行任务时，stdout 只出约定事件；日志走 stderr。`--help` 保持人类文本，可继续打到 stdout。Agent 不解析 `--help`。退出码可区分用法错误与运行失败。
7. **默认可跑，专家可调。** 默认路径保持傻瓜式。高级参数仍暴露给 Agent 和评测，但不作为完成任务的前提。
8. **新功能同时交付 Agent 面。** 没有自描述、结构化输出和查询方式的功能，不算完成。

## 6. 目标架构

```text
Any Agent -----> isat catalog / describe
Any Agent -----> isat_* CLI -----> work dir files
Human ---------> sfm-gui / sfm-viewer -----> 同一套 CLI 和文件
```

四层，后一层不得绕过前一层另搞一套：

- 契约层：事件、退出码、工作目录、自描述目录。
- 能力层：现有 `isat_*`，加上发现、预检、结果查询。
- 客户端层：GUI、Viewer、未来 MCP。它们消费契约，不发明私有成功条件。
- Agent 层：任意外部 Agent 只依赖目录和 CLI，不依赖某一家模型或 MCP。

MCP 可以后做，而且必须调用这一层，不能把 GUI 自动化或屏幕操作包一层。

## 7. 要实现的框架

实现开始后新增现行设计 `docs/design/agent.md`，并更新：

- [`docs/design/README.md`](../design/README.md)
- [`docs/design/conventions.md`](../design/conventions.md)
- [`AGENTS.md`](../../AGENTS.md)

在代码落地之前，不要把尚未实现的命令写成现行能力。

### 7.1 统一发现入口 `isat`

新增 `src/cli/isat.cpp`：

- `isat --help` / `isat --version`
- `isat catalog`
- `isat describe <tool>`

`catalog` / `describe` 的 stdout 使用 `ISAT_EVENT`，便于和其它命令共用同一解析器。

目录字段至少包括：`name`、`summary`、`args[]`、`inputs[]`、`outputs[]`、`events[]`、`artifacts[]`、`exit_codes`。

补齐 `isat_project --help`。各工具现有 `--help` 继续给人看。

### 7.2 共享运行时

把各 CLI 里复制的 `printEvent` 收成 `src/cli/cli_events.*`，与现有 `src/cli/cli_logging.*` 并列。

统一：

- 事件形状：`{"type","ok","data"}`，失败加 `error` 和稳定 `code`。
- 退出码：`0` 成功，`2` 用法/参数错误，`1` 运行失败。
- 产物缺失即使进程曾返回 `0`，查询层也判失败。
- 会改状态或产出结果的命令，结束时发完成事件。
- 可选 `--params job.json`。
- 长任务支持 `--dry-run`：检查输入、将调用的阶段和将写出的路径，不占 GPU。

先收口默认流水线工具。已知漂移：

- `isat_project inspect` / `ls` 裸 JSON
- `isat_ba_replay` 人类文本到 stdout
- `isat_seed_eval` 结果字段不在 `data` 里
- `isat_sfm` 失败不发 `pipeline.end ok:false`

### 7.3 查询命令

只读，输出 `ISAT_EVENT`，不启动 Viewer：

- `isat inspect-dataset --input DIR`：影像数量、扩展名、可疑文件抽样。
- `isat inspect-work --work DIR`：项目是否存在、阶段产物、当前 `run_id`、日志目录、是否可续跑。
- `isat inspect-result --work DIR`：输入数、注册数、注册率、未注册清单路径、稀疏点数、模型路径、耗时。

注册率分母用本次 `images_all.json`。查询层要能读 COLMAP `.bin` / `.txt`。可参考现有 `scripts/isat_report.py` 的读法，但查询接口必须是 CLI，不是 HTML 报告。

本分支先做结果级查询。逐轨迹查询 `inspect-model` 作为下一刀，仍走 CLI，不走窗口。

### 7.4 权威状态

人与 Agent 共用：

- `project.iat`
- 任务快照
- `images_all.json`
- `incremental_sfm/`
- `logs/run_*/events.ndjson`

本分支先做：

- 仅有 `project.iat` 的工作目录，GUI 也能打开。
- `fixIntrinsics` 进入项目或任务快照，或至少能被 `inspect-work` 读到。
- Continue / Rebuild 的清理规则写成 `isat_sfm` 可调用的明确行为。

GUI sidecar 可以留作界面偏好，但不能再承载求解所需状态。

### 7.5 GUI / Viewer

- GUI 继续给人用，按钮最终落到已编目 CLI。Agent 不模拟点击。
- Viewer 继续给人看点云、相机和轨迹。打开方式保持命令行可启动，并补 `--help`。
- 打开 Viewer 不是 Agent 验收步骤。

### 7.6 任意 Agent 的用法

安装或构建完成后，Agent 只需要：

1. 找到 `isat`：`PATH`、`--cli-dir` 或 `ISAT_BIN_DIR`。
2. 跑 `isat catalog`。
3. 按目录调用 `inspect-*` 与 `isat_sfm`。
4. 用事件和退出码判断成败。

文档给 Agent 的入口是 `docs/design/agent.md` 加上 `isat catalog`，不是 Viewer Help。

## 8. 实施顺序

每一步都保持现有 `isat_sfm -i -w` 可用。

1. 确认工作区是 `feat/agent-native`。本交接写入时，分支已从 `origin/main` 建好。
2. 写 `docs/design/agent.md`，并更新 design README、conventions、AGENTS.md。
3. 实现 `isat catalog/describe/--version`。`--help` 保持 stdout 人类文本。补齐 `isat_project` 顶层帮助。
4. 落地 `cli_events`，收口默认流水线完成事件、退出码、失败 `pipeline.end`。
5. 实现三个 `inspect-*`，并用小数据做无界面验收：只靠 catalog + inspect + `isat_sfm` 跑通并判断注册率。
6. 对齐 GUI 打开与重建关键状态，使 Agent 跑完的工作目录能被人用 GUI 接着看。
7. Viewer 补 `--help`。查看仍给人用。MCP 适配器等 CLI 契约稳定后再单独立项。

建议待办：

- [ ] 撰写 `docs/design/agent.md`，并更新 design README、conventions、AGENTS.md
- [ ] 新增 `isat` 发现入口：`catalog` / `describe` / `--version` / `--help`
- [ ] 落地 `cli_events`，收口默认流水线事件形状、退出码和失败 `pipeline.end`
- [ ] 实现 `inspect-dataset` / `inspect-work` / `inspect-result`
- [ ] 对齐 GUI 打开与重建关键状态
- [ ] 为 Viewer 启动器补 `--help`

## 9. 本分支先不做

- 不改 SfM 算法和默认参数哲学。
- 不做屏幕自动化。
- 不在 main 上重做尚未合入的控制点编辑器。
- 不先做 MCP、任务队列、远程多租户。
- 不要求打开 GUI 或 Viewer 才能完成重建与验收。

## 10. 验收

- 从未见过界面的 Agent，只使用 `isat catalog`、`isat describe`、`inspect-*` 和 `isat_sfm`，能对给定影像目录完成重建，并报告注册率与产物路径。
- 默认流水线工具在真正执行任务时，stdout 可按行解析；失败有非零退出码和 `ok:false` 事件。
- `--help` 仍是人类文本。
- GUI 仍能建项、导入、重建、打开 Viewer。
- 新增或修改的公开命令都出现在 catalog 中，并有测试。

建议测试命令：

```bash
./build.sh
cmake --build build -j$(nproc)
ctest --test-dir build --output-on-failure
npm --prefix sfm-gui run check
npm --prefix sfm-viewer run check
```

## 11. 仓库约定

- C++17，LLVM 风格，两空格，100 列。格式以根目录 `.clang-format` 为准。
- CLI 文件：`src/cli/isat_*.cpp`。
- 新源文件要更新对应 `CMakeLists.txt`。
- 提交信息用简洁祈使句，例如 `feat(cli): ...`、`docs: ...`。
- Agent 不得在 commit 里署名，不得加 `Co-authored-by` / `Made-with` 之类 trailer。
- 不要改 `git config user.name` / `user.email`。
- 构建出树进行。不要提交 `build/` 或本机配置。

## 12. 接手后先做的事

1. 打开 `/home/jones/Git/01jones/insight-at/feat-agent-native/InsightAT`。
2. 确认当前分支是 `feat/agent-native`。
3. 读本文和 [`docs/design/`](../design/README.md)。
4. 按第 8 节顺序实现，不要改 Viewer 编辑分支和现有 main 目录。
5. 用中文回复用户。
