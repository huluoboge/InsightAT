# 2026-12-24 鱼眼项目 JSON、轨迹 IDC 与 Viewer 往返

## 目标

完成 T07：模型与 `k4` 在项目、任务快照、`images_all.json`、轨迹 IDC 和 Viewer 之间往返一致。

## 当时的问题

项目 cereal 已经能保存鱼眼 `k4`、视场和成像圆，但 `project_loader` 不读 `fov_deg`。旧轨迹 IDC 缺少可选 blob 时，加载后的向量保持为空。Viewer 二进制用稠密数组映射模型 ID，`EQUIRECTANGULAR` 的官方 ID 是 `17`，会被读成 `PINHOLE` 并可能把后续相机记录读偏。

## 决定

1. `images_all.json` 读回 `camera_model`、`k4`、`fov_deg`、成像圆和 `theta_max`。
2. 轨迹 IDC 对 Brown / 鱼眼 / 全景三种 `camera_model` 和 `k4` 往返。缺可选 blob 时填 Brown 且 `k4=0`。
3. Viewer 二进制加载改用官方模型 ID 表，补上 `EQUIRECTANGULAR` 的名称、参数个数 `2` 和 ID `17`。文本缓存使用同一套 ID。未知 ID 直接失败。
4. 本任务只做读取，不改渲染策略，也不改默认几何、两视图或三角化。

## 验证

- `cmake --build build -j$(nproc)` 成功。
- `ProjectSerializationTests`、`TrackStoreIdcTests`、`SerializationTests` 通过。
- `npm --prefix sfm-viewer run check` 通过。
- 完整 CTest 25/25 通过。
- 另核对：三种模型 `create → set-camera → create-at-task → extract` 后快照和 `images_all.json` 参数不丢；Viewer 读鱼眼/全景文本、二进制和文本缓存后模型与观测不错位。

## 留下的限制

- Viewer 能读全景模型，但仍按现有针孔焦距/主点规则显示，没有单独的全景渲染。
- `isat_project inspect -t` 对部分任务详情仍可能因 cereal JSON 解析失败而中止；快照内容以项目文件和 extract 为准。
- cascade 均值描述子仍可能读到未过滤的旧特征；T03 验收标准没有要求改这一点。
- 默认几何仍不是鱼眼模型几何。
