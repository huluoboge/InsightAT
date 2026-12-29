#!/usr/bin/env python3
"""Triangulate surveyed point image picks and evaluate after GCP-only Sim(3)."""

import csv
import hashlib
import json
import math
import pathlib
import struct
import sys

import numpy as np


ROOT = pathlib.Path("/tmp/insightat-second-batch/aerial-pilot")
MODEL = ROOT / "work-default-refine-on/incremental_sfm/colmap/sparse/0"
OBS_FILE = ROOT / "input/gcp/gcp_obs.csv"
COORD_FILE = ROOT / "input/gcp/GCP_MN95.txt"
MANIFEST_FILE = ROOT / "input/MANIFEST.json"


def sha256(path):
    h = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            h.update(block)
    return h.hexdigest()


def read_cameras(path):
    model_param_count = {0: 3, 1: 4, 2: 4, 3: 5, 4: 8, 5: 8, 6: 12,
                         7: 5, 8: 4, 9: 5, 10: 12}
    names = {0: "SIMPLE_PINHOLE", 1: "PINHOLE", 2: "SIMPLE_RADIAL",
             3: "RADIAL", 4: "OPENCV", 5: "OPENCV_FISHEYE",
             6: "FULL_OPENCV", 7: "FOV", 8: "SIMPLE_RADIAL_FISHEYE",
             9: "RADIAL_FISHEYE", 10: "THIN_PRISM_FISHEYE"}
    with path.open("rb") as f:
        count = struct.unpack("<Q", f.read(8))[0]
        cameras = {}
        for _ in range(count):
            camera_id, model_id = struct.unpack("<Ii", f.read(8))
            width, height = struct.unpack("<QQ", f.read(16))
            nparams = model_param_count[model_id]
            params = struct.unpack("<" + "d" * nparams, f.read(8 * nparams))
            cameras[camera_id] = {
                "model": names[model_id], "model_id": model_id,
                "width": width, "height": height, "params": params,
            }
    return cameras


def read_images(path):
    images = {}
    with path.open("rb") as f:
        count = struct.unpack("<Q", f.read(8))[0]
        for _ in range(count):
            image_id = struct.unpack("<I", f.read(4))[0]
            qvec = np.array(struct.unpack("<4d", f.read(32)), dtype=float)
            tvec = np.array(struct.unpack("<3d", f.read(24)), dtype=float)
            camera_id = struct.unpack("<I", f.read(4))[0]
            name_bytes = bytearray()
            while True:
                c = f.read(1)
                if not c or c == b"\0":
                    break
                name_bytes.extend(c)
            name = name_bytes.decode("utf-8")
            num_points2d = struct.unpack("<Q", f.read(8))[0]
            f.seek(num_points2d * (8 + 8 + 8), 1)
            images[pathlib.Path(name).stem] = {
                "image_id": image_id, "qvec": qvec, "tvec": tvec,
                "camera_id": camera_id, "name": name,
            }
    return images


def quat_rotation(q):
    w, x, y, z = q / np.linalg.norm(q)
    return np.array([
        [1 - 2 * (y*y + z*z), 2 * (x*y - z*w), 2 * (x*z + y*w)],
        [2 * (x*y + z*w), 1 - 2 * (x*x + z*z), 2 * (y*z - x*w)],
        [2 * (x*z - y*w), 2 * (y*z + x*w), 1 - 2 * (x*x + y*y)],
    ])


def distort(x, y, camera):
    model = camera["model"]
    p = camera["params"]
    if model in ("SIMPLE_PINHOLE", "PINHOLE"):
        return x, y
    if model == "OPENCV":
        k1, k2, p1, p2 = p[4:8]
        r2 = x*x + y*y
        radial = 1 + k1*r2 + k2*r2*r2
        return (x*radial + 2*p1*x*y + p2*(r2 + 2*x*x),
                y*radial + p1*(r2 + 2*y*y) + 2*p2*x*y)
    raise ValueError(f"Unsupported output camera model: {model}")


def camera_intrinsics(camera):
    p = camera["params"]
    if camera["model"] == "PINHOLE":
        return p[0], p[1], p[2], p[3]
    if camera["model"] == "OPENCV":
        return p[0], p[1], p[2], p[3]
    raise ValueError(f"Unsupported output camera model: {camera['model']}")


def inverse_distort(xd, yd, camera):
    x, y = xd, yd
    for _ in range(40):
        x_est, y_est = distort(x, y, camera)
        dx, dy = xd - x_est, yd - y_est
        x += dx
        y += dy
        if dx*dx + dy*dy < 1e-24:
            break
    return x, y


def project(point, image, camera):
    R = image["R"]
    xc = R @ point + image["tvec"]
    if xc[2] <= 0:
        return None
    fx, fy, cx, cy = camera_intrinsics(camera)
    xd, yd = distort(xc[0] / xc[2], xc[1] / xc[2], camera)
    return np.array([fx * xd + cx, fy * yd + cy])


def triangulate(observations, images, cameras):
    rays = []
    for obs in observations:
        image = images.get(obs["image"])
        if image is None:
            continue
        camera = cameras[image["camera_id"]]
        fx, fy, cx, cy = camera_intrinsics(camera)
        xn, yn = inverse_distort((obs["x"] - cx) / fx,
                                 (obs["y"] - cy) / fy, camera)
        ray_cam = np.array([xn, yn, 1.0])
        ray_cam /= np.linalg.norm(ray_cam)
        direction = image["R"].T @ ray_cam
        center = -image["R"].T @ image["tvec"]
        rays.append((obs, image, camera, center, direction))
    if len(rays) < 2:
        return None

    A = np.zeros((3, 3))
    b = np.zeros(3)
    for _, _, _, center, direction in rays:
        M = np.eye(3) - np.outer(direction, direction)
        A += M
        b += M @ center
    if np.linalg.cond(A) > 1e12:
        return None
    point = np.linalg.solve(A, b)

    # Refine the linear ray intersection against all distorted image picks.
    for _ in range(20):
        residuals = []
        jacobian = []
        eps = max(np.linalg.norm(point) * 1e-7, 1e-5)
        for obs, image, camera, _, _ in rays:
            pred = project(point, image, camera)
            if pred is None:
                continue
            residuals.extend(pred - np.array([obs["x"], obs["y"]]))
            cols = []
            for axis in range(3):
                offset = np.zeros(3)
                offset[axis] = eps
                plus = project(point + offset, image, camera)
                minus = project(point - offset, image, camera)
                if plus is None or minus is None:
                    cols.append(np.zeros(2))
                else:
                    cols.append((plus - minus) / (2 * eps))
            jacobian.extend(np.array(cols).T.tolist())
        r = np.asarray(residuals)
        J = np.asarray(jacobian)
        if J.shape[0] != len(r) or not len(r):
            break
        delta, *_ = np.linalg.lstsq(J, -r, rcond=None)
        point += delta
        if np.linalg.norm(delta) < max(np.linalg.norm(point) * 1e-10, 1e-8):
            break

    errors = []
    positive_depths = 0
    for obs, image, camera, _, _ in rays:
        pred = project(point, image, camera)
        if pred is not None:
            errors.append(float(np.linalg.norm(pred - [obs["x"], obs["y"]])))
            positive_depths += 1
    if not errors:
        return None
    return {
        "xyz": point,
        "observations": len(errors),
        "reprojection_rmse_px": math.sqrt(sum(e*e for e in errors) / len(errors)),
        "reprojection_max_px": max(errors),
        "positive_depth_observations": positive_depths,
    }


def fit_similarity(source, target):
    source = np.asarray(source, dtype=float)
    target = np.asarray(target, dtype=float)
    source_mean = source.mean(axis=0)
    target_mean = target.mean(axis=0)
    X = source - source_mean
    Y = target - target_mean
    U, singular, Vt = np.linalg.svd(X.T @ Y / len(source))
    correction = np.eye(3)
    correction[2, 2] = np.linalg.det(U @ Vt)
    rotation = Vt.T @ correction @ U.T
    scale = float(np.sum(singular * np.diag(correction)) /
                  np.sum(X * X) * len(source))
    translation = target_mean - scale * rotation @ source_mean
    return scale, rotation, translation


def main():
    manifest = json.loads(MANIFEST_FILE.read_text())
    policy = manifest["point_split_and_evaluation_policy"]
    control_ids = set(map(int, policy["control_ids"]))
    holdout_ids = set(map(int, policy["holdout_cp_ids"]))
    if control_ids & holdout_ids:
        raise RuntimeError("Control/hold-out IDs overlap")

    coordinates = {}
    for line in COORD_FILE.read_text().splitlines():
        fields = line.split()
        if len(fields) == 4:
            coordinates[int(fields[0])] = np.array(list(map(float, fields[1:])))

    observations = {}
    with OBS_FILE.open(newline="") as stream:
        for row in csv.reader(stream, delimiter=" ", skipinitialspace=True):
            row = [value for value in row if value]
            if not row or row[0].startswith("#"):
                continue
            point_id = int(row[0])
            observations.setdefault(point_id, []).append({
                "image": row[1], "x": float(row[2]), "y": float(row[3]),
            })
    observed_ids = set(observations)
    if observed_ids != control_ids | holdout_ids:
        raise RuntimeError("Observed point IDs do not match split manifest")

    cameras = read_cameras(MODEL / "cameras.bin")
    images = read_images(MODEL / "images.bin")
    for image in images.values():
        image["R"] = quat_rotation(image["qvec"])
    if len(images) != 32:
        raise RuntimeError(f"Expected 32 registered images, got {len(images)}")

    # Triangulated points use only their image-space measurements here.
    tri = {pid: triangulate(obs, images, cameras)
           for pid, obs in observations.items()}
    missing_controls = sorted(pid for pid in control_ids
                              if tri.get(pid) is None or pid not in coordinates)
    if missing_controls:
        raise RuntimeError(f"Cannot align; missing controls {missing_controls}")

    # Fit the 7-DoF similarity using only the 8 predeclared control IDs.
    control_src = np.array([tri[pid]["xyz"] for pid in sorted(control_ids)])
    control_dst = np.array([coordinates[pid] for pid in sorted(control_ids)])
    scale, rotation, translation = fit_similarity(control_src, control_dst)
    control_errors = {}
    for pid in sorted(control_ids):
        aligned = scale * rotation @ tri[pid]["xyz"] + translation
        error = aligned - coordinates[pid]
        control_errors[str(pid)] = {
            "xyz_error_m": error.tolist(),
            "error_3d_m": float(np.linalg.norm(error)),
            "triangulated_reprojection_rmse_px":
                tri[pid]["reprojection_rmse_px"],
        }

    # Only after the fit is fixed are hold-out surveyed coordinates compared.
    holdout_errors = {}
    for pid in sorted(holdout_ids):
        if tri.get(pid) is None or pid not in coordinates:
            holdout_errors[str(pid)] = {
                "status": "unavailable",
                "observation_count": len(observations.get(pid, [])),
            }
            continue
        aligned = scale * rotation @ tri[pid]["xyz"] + translation
        error = aligned - coordinates[pid]
        holdout_errors[str(pid)] = {
            "xyz_error_m": error.tolist(),
            "error_3d_m": float(np.linalg.norm(error)),
            "triangulated_reprojection_rmse_px":
                tri[pid]["reprojection_rmse_px"],
            "observation_count": tri[pid]["observations"],
        }
    values = [entry["error_3d_m"] for entry in holdout_errors.values()
              if "error_3d_m" in entry]
    result = {
        "protocol": policy["protocol"],
        "source_frame": "SfM arbitrary frame; final 7-DoF Sim(3) fitted on 8 GCP only",
        "holdout_policy": "22 hold-out coordinates used only after Sim(3) was fixed",
        "intrinsics_limit": policy["intrinsics_policy"],
        "registered_images": len(images),
        "camera_models": {str(k): v for k, v in cameras.items()},
        "sim3": {
            "scale": scale,
            "rotation": rotation.tolist(),
            "translation": translation.tolist(),
        },
        "control_ids": sorted(control_ids),
        "control_errors": control_errors,
        "holdout_cp_ids": sorted(holdout_ids),
        "holdout_errors": holdout_errors,
        "holdout_summary_m": {
            "evaluated": len(values),
            "missing": len(holdout_ids) - len(values),
            "rmse_3d": math.sqrt(sum(v*v for v in values) / len(values))
            if values else None,
            "mean_3d": sum(values) / len(values) if values else None,
            "median_3d": float(np.median(values)) if values else None,
            "max_3d": max(values) if values else None,
        },
        "input_sha256": {
            "MANIFEST.json": sha256(MANIFEST_FILE),
            "gcp_obs.csv": sha256(OBS_FILE),
            "GCP_MN95.txt": sha256(COORD_FILE),
            "cameras.bin": sha256(MODEL / "cameras.bin"),
            "images.bin": sha256(MODEL / "images.bin"),
        },
    }
    out = ROOT / "checkpoint-evaluation.json"
    out.write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result, indent=2))
    print(f"\nWrote {out}")


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        raise
