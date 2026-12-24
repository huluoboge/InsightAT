# 编码与仓库约定

本文件描述当前代码使用的约定。格式以仓库根目录 `.clang-format` 为准：LLVM 风格、两空格缩进、100 列、命名空间内容不额外缩进。

## 源码布局

```text
src/
├── algorithm/     # 求解与流水线算法。不含 Qt
│   ├── modules/   # camera、extraction、retrieval、matching、geometry、sfm、cascade hash
│   ├── io/        # IDC、geopack、轨迹 IDC、EXIF
│   └── export/    # 点云着色与 COLMAP 导出骨架
├── cli/           # isat_* 可执行文件
├── database/      # 项目模型与 Cereal
└── util/
```

产品界面在 `sfm-gui/` 和 `sfm-viewer/`。

## 依赖规则

| 目录 | 可依赖 `src/database/` |
|------|------------------------|
| `src/algorithm/modules/`、`src/algorithm/io/` | 否。内参以 `insight::camera::Intrinsics` 传入 |
| `src/algorithm/export/ColmapExporter.*` | 是。默认 COLMAP 成果由 `isat_incremental_sfm` 写出 |
| `src/database/` | — |
| `src/cli/` 中的项目与相机工具 | 是 |
| `src/cli/` 中的求解阶段 | 通过 JSON / IDC 读入，不把 `Project` 交给求解器 |
| `src/util/` | 否 |

求解路径必须能在无桌面 UI 的情况下运行。

## 命名

| 对象 | 规则 | 例子 |
|------|------|------|
| 源文件 / 头文件 | `snake_case` | `track_store.h` |
| CLI | `isat_<verb>.cpp` | `isat_tracks.cpp` |
| 函数 / 方法 | `snake_case` | `save_track_store_to_idc` |
| 类型 | `PascalCase` | `TrackStore` |
| 枚举值 / 常量 | `kPascalCase` | `kAlive` |
| 宏 | `UPPER_SNAKE` | `TRACK_STORE_H` |
| 命名空间 | `snake_case` | `insight::sfm` |

头文件使用 `#pragma once`。`.cpp` 先包含对应头文件，再按组包含标准库、第三方和本仓库头文件。

## 错误与日志

- 算法层使用 glog。可恢复错误返回 `false` / `std::optional`。
- CLI 的机器可读结果走 stdout 的 `ISAT_EVENT`，日志走 stderr。细节见 [pipeline.md](pipeline.md) 和 [agent.md](agent.md)。
- `main` 捕获命令行解析错误并返回 `2`；运行失败返回 `1`。
- 新的公开命令要同时出现在 `isat catalog` 中，并提供结构化查询或完成事件。

## 序列化

项目模型用带版本的 Cereal。流水线二进制用 IDC。不要为了局部方便删掉仍需兼容的旧字段。细节见 [data.md](data.md)。
