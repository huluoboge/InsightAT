# 2026-12-22 文档分层与现行设计重建

## 目标

把根目录和 `docs/` 里互相覆盖的说明，收成按职责分开的文档体系。

## 当时的问题

- `docs/report/` 已经成体系，但 `TECHNICAL_STATUS` 又写了一份长篇现状，且文首仍停在 `0.2.5` / `305bbd1`。
- 2026-09-28 归档把旧设计稿一起冻住后，仓库里没有一份持续维护的现行设计。
- 图片分散在 `docs/images/`、`docs/report/figures/` 和 `docs/` 根目录。
- 归档内容与当前实现已经不一致，入口说明也没有把后来补上的报告算进现行文档。

## 决定

1. 现行设计放在 `docs/design/`，按当前代码重写，并随实现维护。
2. 技术报告继续作为成体系叙述，插图改放到 `docs/assets/report/`。
3. `TECHNICAL_STATUS` 收缩为现状看板，不再承担完整设计说明书。
4. 开发过程写入 `docs/journal/`，按日期追加。
5. `docs/archive/` 保持冻结，只更新入口说明。
6. 文档图片集中到 `docs/assets/`。
7. 删除只做转发的根目录 `DOCKER_BUILD.md`。

## 验证

- 检查现行文档中的旧路径引用：`docs/images/`、`docs/BA_SNAPSHOT_FORMAT.md`、`DOCKER_BUILD.md`。
- 归档正文保持原样。

## 结果

文档地图见 [`docs/README.md`](../README.md)。现行设计入口见 [`docs/design/README.md`](../design/README.md)。
