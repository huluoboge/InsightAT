#!/usr/bin/env python3
"""Reproduce the superseded row/column-convention Sim(3) evaluation."""

import csv
import importlib.util
import json
import pathlib

import numpy as np


ROOT = pathlib.Path("/tmp/insightat-second-batch/aerial-pilot")
SCRIPT = ROOT / "evaluate_checkpoints.py"
spec = importlib.util.spec_from_file_location("checkpoint_eval", SCRIPT)
ev = importlib.util.module_from_spec(spec)
spec.loader.exec_module(ev)

manifest = json.loads(ev.MANIFEST_FILE.read_text())
policy = manifest["point_split_and_evaluation_policy"]
controls = set(map(int, policy["control_ids"]))
holdouts = set(map(int, policy["holdout_cp_ids"]))
coords = {}
for line in ev.COORD_FILE.read_text().splitlines():
    fields = line.split()
    if len(fields) == 4:
        coords[int(fields[0])] = np.array(list(map(float, fields[1:])))

observations = {}
with ev.OBS_FILE.open(newline="") as stream:
    for row in csv.reader(stream, delimiter=" ", skipinitialspace=True):
        row = [value for value in row if value]
        if not row or row[0].startswith("#"):
            continue
        observations.setdefault(int(row[0]), []).append({
            "image": row[1], "x": float(row[2]), "y": float(row[3]),
        })

cameras = ev.read_cameras(ev.MODEL / "cameras.bin")
images = ev.read_images(ev.MODEL / "images.bin")
for image in images.values():
    image["R"] = ev.quat_rotation(image["qvec"])
triangulated = {
    pid: ev.triangulate(rows, images, cameras)
    for pid, rows in observations.items()
}

# This intentionally reproduces the superseded bug: U*D*Vt is the row-vector
# rotation for X @ R, but it was applied to column vectors as R @ X.
control_ids = sorted(controls)
source = np.array([triangulated[pid]["xyz"] for pid in control_ids])
target = np.array([coords[pid] for pid in control_ids])
source_mean = source.mean(axis=0)
target_mean = target.mean(axis=0)
X = source - source_mean
Y = target - target_mean
U, singular, Vt = np.linalg.svd(X.T @ Y / len(source))
D = np.eye(3)
D[2, 2] = np.linalg.det(U @ Vt)
rotation = U @ D @ Vt
scale = float(np.sum(singular * np.diag(D)) / np.sum(X * X) * len(source))
translation = target_mean - scale * rotation @ source_mean


def errors_for(ids):
    results = {}
    for pid in sorted(ids):
        predicted = scale * rotation @ triangulated[pid]["xyz"] + translation
        delta = predicted - coords[pid]
        results[str(pid)] = {
            "xyz_error_m": delta.tolist(),
            "error_3d_m": float(np.linalg.norm(delta)),
            "triangulated_reprojection_rmse_px":
                triangulated[pid]["reprojection_rmse_px"],
            "observation_count": triangulated[pid]["observations"],
        }
    return results


control_errors = errors_for(controls)
holdout_errors = errors_for(holdouts)
values = [r["error_3d_m"] for r in holdout_errors.values()]
result = {
    "status": "superseded; preserved reproduction of the pre-fix calculation",
    "known_error": "row-vector rotation U*D*Vt was incorrectly applied to column vectors",
    "protocol": policy["protocol"],
    "source_frame": "SfM arbitrary frame; this obsolete Sim(3) was fitted on 8 GCP only",
    "holdout_policy": "22 hold-out coordinates compared only after the obsolete transform was fixed",
    "sim3": {
        "scale": scale,
        "rotation": rotation.tolist(),
        "translation": translation.tolist(),
    },
    "control_errors": control_errors,
    "holdout_errors": holdout_errors,
    "holdout_summary_m": {
        "evaluated": len(values),
        "missing": 0,
        "rmse_3d": float(np.sqrt(np.mean(np.square(values)))),
        "mean_3d": float(np.mean(values)),
        "median_3d": float(np.median(values)),
        "max_3d": float(np.max(values)),
    },
}
out = ROOT / "checkpoint-evaluation-pre-fix.json"
out.write_text(json.dumps(result, indent=2) + "\n")
print(json.dumps(result["holdout_summary_m"], indent=2))
print(f"Wrote {out}")
