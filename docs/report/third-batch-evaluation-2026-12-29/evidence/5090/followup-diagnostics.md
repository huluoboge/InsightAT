---
cursor:
  subagentId: "bc-9b871527-1adb-511a-8e0f-8a2598d3bfce"
---

# Third-batch follow-up diagnostics

These are read-only source inspections and controlled CLI trials on the clean
`feature/pinhole` checkout at `89fb31ef03fc309cff9bab7780ae42b0fcde09d8`.
No product source, default, or repository document was changed. Raw images and
feature caches are not included in the archived evidence.

## 1. Stereo vault initialization

### Input and camera setup

The 40-image sample contains 20 synchronized stereo pairs at 2448×2048. The
image manifest maps `cam_0/` to camera ID 1 and `cam_1/` to camera ID 2. In
`images_all.json`, indices 0–19 are the `cam_0` images and 20–39 are their
`cam_1` counterparts; e.g. indices 0 and 20 are the synchronized
`Cam_0_0100.jpg` / `Cam_1_0100.jpg` pair. All source dimensions are below
`--image-max-dim 3200`, so the images are not resized.

There is no EXIF camera make/model or formal independent calibration. The
camera estimator first used its 35-mm fallback, `fx=fy=2581.8945 px` for each
camera, with principal point `(1224,1024)` and zero distortion. The automatic
focal-from-geo stage then used 294 cross-camera constraints per camera and
clamped both estimates to the allowed lower bound, `fx=fy=856.8 px`
(constraint median 1713.6 px; allowed range 856.8–3427.2 px). The matching
logs report the estimator’s rank-2 solution at that lower bound. The source
Metashape project has a common adjusted focal of 3640 px, but that value was
adjusted using control points and is not an independent laboratory
calibration.

### Rejected-pair evidence

An INFO-level replay of the balanced initialization profile (`min E inliers
100`, max forward-motion ratio 0.95, minimum per-point angle 2°, median-angle
fallback 20° → 15° → 10°) attempted 125 distinct pairs over three fallback
passes (375 trials):

- All 125 distinct candidates passed the E-RANSAC count gate; inlier counts
  ranged from 1,787 to 9,580 (median 5,824). No candidate was rejected by the
  forward-motion gate.
- 64 same-camera candidates yielded fewer than the required 8 triangulated
  tracks after the positive-depth/per-point-angle checks: 60 yielded 0, 3
  yielded 1, and 1 yielded 3.
- The other 61 candidates were cross-camera pairs. Each reached two-view BA,
  with 1,663–1,996 robust inlier tracks and 0.414–0.665 px RMSE, but every
  median triangulation angle was only 8.55863°–8.98237° (median 8.79403°).
  Thus all 61 failed even the final 10° fallback; across three passes this
  produced 183 median-angle rejections.
- The original complete pipeline also ended with “No initial pair found after
  trying 500 pairs.” All four seed-evaluation profiles reported zero
  registered images and zero triangulated points.

This identifies the operative gate rather than a lack of image matches: the
cross-camera candidates have abundant matches and low reprojection error, but
the current focal estimate makes their reconstructed median ray intersection
angle fall below the configured floor. Same-camera pairs are separately
unusable because their positive-depth/per-point-angle-filtered tracks do not
reach eight.

### Small CLI contrasts

Each run below forces synchronized pair `(0,20)`, limits output to the initial
two registered images, and reuses the already computed feature/track/geometry
inputs. These are initialization diagnostics, not full reconstructions:

| Camera focal used | Median angle | E-RANSAC inliers | Outcome at requested median gate |
|---|---:|---:|---|
| Current focal-from-geo, 856.8 px | 8.82558° | 2,152 / 3,452 | Rejected at 20°, 15°, and 10° |
| EXIF 35-mm fallback, 2581.8945 px | 15.5434° | 3,325 / 3,452 | Fallback from 20° to 15° accepts; 3,298 inlier tracks |
| Metashape adjusted value, 3640 px | 21.6928° | 3,326 / 3,452 | Accepted at 20°; 3,300 inlier tracks |
| Current 856.8 px, angle floor relaxed to 5° | 8.82558° | 2,152 / 3,452 | Accepted at 5°; 1,780 inlier tracks |

These controlled results strongly implicate the 856.8 px estimate interacting
with the median-angle gate. They do not prove that 3640 px is the true
calibration: it is only an adjusted Metashape value. The low-angle 5° run
demonstrates that the pair can initialize when the gate is relaxed; it is not
evidence that the relaxed threshold is appropriate for production.

The commands, full INFO logs, per-run exit codes and timing files are in
`followup-diagnostics/vault-*`. The approximate-focal project JSONs are also
retained so the controlled input values can be checked.

## 2. `drone_heig_2019` fixed-intrinsics values and split-control feasibility

The earlier `all_intrinsics_fixed` run used `--fix-intrinsics` with the EXIF
camera estimate; it did not import an independent calibration file. The
fixed values were:

- Image: 5472×3648; principal point `(2736,1824)`.
- `fx=fy=4256.0005219 px`.
- Brown/OpenCV radial/tangential distortion: `k1=k2=k3=p1=p2=0` (and `k4=0`
  in the pipeline project).
- Metadata source: EXIF `Make=senseFly`, `Model=S.O.D.A.`, and
  `exif_focal35mm`; the numeric focal is the 35-mm-equivalent estimate.

The input and final values are preserved in the prior archive at
`drone-diagnostics/all_intrinsics_fixed/{images_all.json,result.json,
camera_estimate_meta.json}`. The adjusted baseline and the CP comparison are
at `drone-diagnostics/baseline/result.json` and
`drone-diagnostics/comparison-metrics.json`.

The requested “fix focal only” and “fix distortion only” runs cannot be
expressed with the current public CLI/configuration without changing source:
`--fix-intrinsics` freezes the complete intrinsic vector, and camera JSON
`intrinsics_mode` only accepts `fixed` or `refine` for the whole camera.
Neither exposes a per-parameter fixed mask. The internal staged BA mask is
not a CLI configuration surface, and `--final-refinement-auto-intrinsics`
enables/disables automatic intrinsic optimization as a whole. I therefore
did not label an all-fixed or all-refined rerun as either requested partial
control, and did not add a code path to create one.

## Archive checks

The compact evidence was added under `followup-diagnostics/` and
`SHA256SUMS` was regenerated at the `5090/` archive root. The checksum file
covers all archived files except itself. No source images, feature blobs, or
track caches were copied.
