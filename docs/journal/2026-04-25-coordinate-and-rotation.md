> 历史开发记录，原文来自 `docs/archive/2026-09-28/archive/design/08_coordinate_and_rotation.md`。
> 下文是当时原文，不描述当前系统。现状以 [`docs/design/`](../design/README.md) 为准。

# 08 - Coordinates and rotation conventions

> **ARCHIVED — de-emphasized.** CRS/geodesy is no longer central: reconstruction runs in a local, geodetically unanchored frame (image identity is an index; no CRS transform is applied during the solve), and the `rotation_utils.h` library referenced below **does not exist** in the repository. `CoordinateSystem` survives as project metadata only. Kept for historical traceability only.
>
> Current framing rules: [`2026-04-25-architecture-overview.md`](2026-04-25-architecture-overview.md) · As-is report: [`../report/report.md`](../report/report.md)

This is the most detail-heavy part of InsightAT: strict definitions for photogrammetric consistency.

## 1. Coordinate systems
Handled through GDAL/PROJ, described by `CoordinateSystemDescriptor`.

### Supported kinds
- **EPSG** — numeric codes (e.g. 4326, 3857)
- **WKT** — OpenGIS WKT strings
- **ENU (East–North–Up)** — local tangent frame anchored at a lon/lat origin
- **Local** — abstract local frame with no geodetic tie

### Vertical datum
Ellipsoidal and orthometric heights can be modeled when a `reference_point` (or equivalent) pins the vertical relationship.

## 2. Rotation conventions

Two families are kept explicit to avoid cross-domain confusion:

### 2.1 Omega–Phi–Kappa (ω, φ, κ)
- **Domain** — classical photogrammetry
- **Definition** — **extrinsic** Z–Y–X
- **Use** — collinearity, standard aerial/AT workflows

### 2.2 Yaw–pitch–roll
- **Domain** — UAS, navigation, robotics
- **Definition** — **intrinsic** Z–Y′–X″
- **Frame** — often NED or ENU

## 3. Internal normalization
- **Angles** — all internal math in **radians**; the UI may show **degrees**
- **Library** — `rotation_utils.h` converts between OPK, ypr, quaternions, and `Eigen::Matrix3d`
- **Config** — `CoordinateSystemDescriptor::rotation_convention` records the active convention so transforms stay consistent and avoid ad hoc assumptions

For deeper rotation notes (Chinese), see [dev-notes/rotation/rotation_readme.md](2026-04-25-coordinate-and-rotation.md).
