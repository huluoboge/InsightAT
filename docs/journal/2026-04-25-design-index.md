> 历史开发记录，原文来自 `docs/archive/2026-09-28/develop/design/index.md`。
> 下文是当时原文，不描述当前系统。现状以 [`docs/design/`](../design/README.md) 为准。

# InsightAT Developer Guide Index

**This index covers the current-state design set** — documents that describe the system as implemented. Where a document and the code disagree, **the code wins**; fix the document rather than trusting it.

**Start here:** [2026-04-25-architecture-overview.md](2026-04-25-architecture-overview.md) — what the system is, and just as importantly what it is not.

---

## Current-state docs

### Orientation

| Doc | What it covers |
|-----|----------------|
| [2026-04-25-architecture-overview.md](2026-04-25-architecture-overview.md) | CLI pipeline architecture, process/data contracts, frames and units, hardware model |
| [2026-04-25-why-insight-at.md](2026-04-25-why-insight-at.md) | Why the project exists, with a per-goal status (done / partial / not implemented) |
| [2026-09-28-roadmap-snapshot.md](2026-09-28-roadmap-snapshot.md) | Everything proposed but **not** implemented — do not cite as capability |

### Pipeline and data

| Doc | What it covers |
|-----|----------------|
| [2026-04-25-functional-at-toolkit.md](2026-04-25-functional-at-toolkit.md) | CLI-first toolkit principles, stage composition, IDC/JSON exchange |
| [2026-04-25-cli-io-conventions.md](2026-04-25-cli-io-conventions.md) | stdout / stderr / exit codes, `ISAT_EVENT`, run logs |
| [2026-05-16-idc-format-spec.md](2026-05-16-idc-format-spec.md) | IDC (InsightAT Data Container) binary format |
| [2026-04-25-serialization.md](2026-04-25-serialization.md) | Cereal usage: JSON project files, versioned types, binary archives |
| [2026-04-25-data-model.md](2026-04-25-data-model.md) | `insight::database` types and how much of them the pipeline actually uses |

### Code and repository conventions

| Doc | What it covers |
|-----|----------------|
| [2026-04-25-coding-style.md](2026-04-25-coding-style.md) | Naming, layout, error handling, "do not" list |
| [2026-04-25-directory-organization.md](2026-04-25-directory-organization.md) | Actual repository and `src/` layout |
| [2026-04-25-implementation-details.md](2026-04-25-implementation-details.md) | Dependency boundaries, index-only image/camera identity, `.isat_tracks` schema, tooling rules |

---

## Archived (not current)

Designs that are **not implemented**, were **superseded**, or were **rejected**. Kept for reasoning/traceability only — see [README.md](README.md).

| Doc | Why archived |
|-----|--------------|
| [2026-04-25-parallel-hybrid-sfm.md](2026-04-25-parallel-hybrid-sfm.md) | Cluster → merge → global BA "parallel hybrid SfM"; no such code exists |
| [2026-04-25-qt-ui-framework.md](2026-04-25-qt-ui-framework.md) | Qt 5.15 document/view UI; that route was dropped |
| [2026-04-25-coordinate-and-rotation.md](2026-04-25-coordinate-and-rotation.md) | CRS kinds + OPK/yaw-pitch-roll conventions; de-emphasized, and its `rotation_utils.h` does not exist |
| [2026-04-25-product-overview.md](2026-04-25-product-overview.md) | Application-form product overview (Project / ImageGroup / ATTask, GNSS+IMU+GCP). Superseded: the task/snapshot part **is** implemented (via `isat_project` + the Electron GUI), the Qt-application framing and the CRS-driven solve are not |

---

## Reading order for new contributors

1. **What it is:** [2026-04-25-architecture-overview.md](2026-04-25-architecture-overview.md) → [2026-04-25-functional-at-toolkit.md](2026-04-25-functional-at-toolkit.md) → [2026-04-25-cli-io-conventions.md](2026-04-25-cli-io-conventions.md)
2. **Data on disk:** [2026-05-16-idc-format-spec.md](2026-05-16-idc-format-spec.md) → [2026-04-25-data-model.md](2026-04-25-data-model.md) → [2026-04-25-serialization.md](2026-04-25-serialization.md)
3. **Working on the code:** [2026-04-25-coding-style.md](2026-04-25-coding-style.md) → [2026-04-25-directory-organization.md](2026-04-25-directory-organization.md) → [2026-04-25-implementation-details.md](2026-04-25-implementation-details.md)
4. **Before proposing a feature:** check [2026-09-28-roadmap-snapshot.md](2026-09-28-roadmap-snapshot.md) — it may already be listed there as unbuilt.

For a single consolidated as-is description (architecture, algorithms, benchmarks), see [`../report/report.md`](../report/report.md).
