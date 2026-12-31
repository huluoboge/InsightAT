# Third-batch 5090 evaluation

## Provenance and scope

- Checkout: `feature/pinhole`, clean at `89fb31ef03fc309cff9bab7780ae42b0fcde09d8` (also `origin/feature/pinhole`); no `main` merge, no repository edits.
- The native CLI build completed successfully. Every run used the built CLI from the preceding aerial pilot build and fixed random seed `42`.
- All source fetches used default HTTPS certificate verification. HEIG-VD data are pinned to revision `5f7d2055e75981d829a7bfa5b11b5399d1bbf521`; DTU SampleSet was fetched from its official HTTPS URL. See `inputs/download-manifest.json`.
- No image files, feature caches, match blobs, tracks, dense outputs, or sparse reconstruction binaries are included in this archive. Per-image SHA-256 manifests and compact logs/configs are retained.

## Resolution and pixel-coordinate handling

The original `drone_heig_2019` diagnostic images are 5472×3648. Baseline, fixed-intrinsics, and ±10% focal-start runs set `--image-max-dim 3200`, so extraction/matching uses approximately 3200×2133 (scale 0.5848). The full-resolution comparison sets `--image-max-dim 6000`, so it keeps 5472×3648 (scale 1). In `src/cli/isat_extract.cpp`, images above the limit are resized with `INTER_AREA`; extracted keypoint x/y/scale are multiplied by `image_coord_scale_back` before storage. Camera dimensions and observations therefore stay in original-image pixels; there is no second/manual coordinate scaling in the evaluator.

The third-batch Yverdon run is 5472×3648 with max-dim 6000 (no resize); the stereo vault is 2448×2048 and DTU is 1600×1200, both below their max-dim 3200 (no resize). Camera dimensions in the resulting models match their source dimensions.

## Post-hoc aerial bowl diagnosis

These are diagnostic reruns on the earlier 32-image `drone_heig_2019` scene, retaining its original 8-control/22-hold-out CP split. They are post-hoc comparisons, not a held-out hyperparameter-selection protocol.

| Variant | Registered | 3D hold-out RMSE | Vertical RMSE | Radial quadratic term |
|---|---:|---:|---:|---:|
| Original baseline | 32/32 | 0.4489 m | 0.4411 m | +0.3139 m/(100 m)²; R² 0.991 |
| Fix all intrinsics | 32/32 | 0.2219 m | 0.1887 m | −0.0008 m/(100 m)² |
| Full-resolution extraction | 32/32 | 0.4483 m | 0.4413 m | +0.3212 m/(100 m)²; R² 0.992 |
| Initial focal 90% | 32/32 | 0.2290 m | 0.2207 m | +0.1513 m/(100 m)² |
| Initial focal 110% | 32/32 | 0.2229 m | 0.2145 m | +0.1457 m/(100 m)² |

Fixed-all-intrinsics materially reduces the bowl term and hold-out error; changing extraction resolution alone does not. This does not establish a causal calibration diagnosis: only `--fix-intrinsics` exists (it fixes every parameter, not principal point alone or a selected subset of distortion terms), while focal perturbations use a calibrated camera strategy and subsequently refine parameters. The original source has no formal calibration certificate. EXIF suggests a 35-mm-equivalent starting focal of 4256 px; the baseline final model is `fx=fy=4394.52`, principal point `(2736,1824)`, `k1=-0.01681`, `k2=0.01584`; the original fixed-intrinsics comparison uses `fx=fy=4256.00`, principal point `(2736,1824)`, zero distortion.

## Third-batch SfM results

DTU control views are `[1,8,15,22,29,36,43,49]`; the other 41 views are evaluated only after a control-only camera-centre Sim(3). All four DTU trials registered 49/49 views. DTU rectified calibration was derived from the matching `pos_###.txt` projection matrices (`fx=2892.3305`, `fy=2883.1755`, `cx=823.2053`, `cy=619.0700`, zero residual distortion); matrix reconstruction and rotation orthogonality checks are in `inputs/dtu-input-audit.json`. The raw, unrectified MATLAB intrinsics were not applied to rectified pixels.

| Scene/run | Registered | 3D hold-out RMSE | Rotation mean | SfM time | Peak sampled RSS | Peak sampled GPU |
|---|---:|---:|---:|---:|---:|---:|
| Yverdon default | 32/32 | 0.6782 m (12 CP) | — | 68.50 s | 1.75 GiB | 2573 MiB |
| Stereo vault default | 0/40 | — | — | failed | 0.63 GiB | 689 MiB |
| DTU set1 default | 49/49 | 0.001135 m (41 views) | 0.6341° | 109.99 s | 0.83 GiB | 819 MiB |
| DTU set1 fixed intrinsics | 49/49 | 0.000745 m (41 views) | 0.0924° | 17.13 s | 0.84 GiB | 819 MiB |
| DTU set6 default | 49/49 | 0.000978 m (41 views) | 0.6126° | 132.17 s | 0.79 GiB | 819 MiB |
| DTU set6 fixed intrinsics | 49/49 | 0.000693 m (41 views) | 0.0784° | 18.32 s | 0.84 GiB | 819 MiB |

The Yverdon set is a separate HEIG-VD Phantom 4 RTK flight (`100_0045`), not the earlier `drone_heig_2019` set. Its independent point group consists of 8 alignment controls and 12 hold-out CPs; point 1002 was excluded before SfM because it has fewer than two image observations. The hold-out vertical RMSE is 0.6737 m (mean +0.0837 m); horizontal RMSE is 0.0780 m. The EXIF-derived initial focal is 3648.00 px; the final self-calibrated model is `fx=fy=3476.07`, `cx=2736`, `cy=1824`, `k1=-0.21206`, `k2=0.04854`. This is not a known calibration.

The vault pipeline matched all 780 candidate pairs (0 pair matcher failures), but incremental SfM could not initialize: after trying 500 initial pairs it reported `No initial pair found`. No partial model or checkpoint score is claimed; run artifacts and failure logs are retained.

## Evaluator correction and convention check

The first DTU set1 default SfM completed 49/49 registrations, but the temporary evaluator matched `rect_001_3_r5000` without allowing the `.png` suffix and incorrectly reported all eight control views missing. The original failure is preserved in `runs/dtu_scan1_default/evaluation.log`; `/tmp/insightat-third-batch-evaluate.py` was corrected to accept image extensions, and the same model was evaluated offline into `pose-evaluation-corrected.json` without rerunning SfM.

The evaluator uses COLMAP `qvec/tvec` as world-to-camera (`X_cam=R X_world+t`), computes camera centres as `-Rᵀt`, and back-projects rays with `Rᵀ`. Its Umeyama/Kabsch Sim(3) scale uses the covariance singular-value sum divided by source variance; hold-out poses/coordinates are not used in fitting. DTU orientation is compared as `R_est Qᵀ` after the control-only world rotation. Input and model dimensions agree; no image-coordinate scale conversion is missing. This review found the evaluator filename-extension bug, but no coordinate-frame or scale error.

## Failures and reproducibility

`failed-pairs.json` records match-stage counts and the vault initialization failure. The CLI exposes aggregate failed-pair counts, not pair identities; the archive therefore does not invent a pair-ID list. Exact commands, native stage timing, RSS/GPU samples, camera/scene configs, logs, manifests, evaluator source, and source/build provenance are preserved under this folder. `SHA256SUMS` covers every archived file except itself.
