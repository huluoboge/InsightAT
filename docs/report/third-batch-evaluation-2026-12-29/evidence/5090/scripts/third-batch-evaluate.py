#!/usr/bin/env python3
"""Evaluate HEIG surveyed points or DTU held-out camera poses post-SfM."""

import argparse
import json
import math
import pathlib
import re
import struct

import numpy as np


MODEL_INFO = {
    0: ("SIMPLE_PINHOLE", 3),
    1: ("PINHOLE", 4),
    2: ("SIMPLE_RADIAL", 4),
    3: ("RADIAL", 5),
    4: ("OPENCV", 8),
    5: ("OPENCV_FISHEYE", 8),
    6: ("FULL_OPENCV", 12),
    7: ("FOV", 5),
    8: ("SIMPLE_RADIAL_FISHEYE", 4),
    9: ("RADIAL_FISHEYE", 5),
    10: ("THIN_PRISM_FISHEYE", 12),
}


def read_cameras(path):
    cameras = {}
    with path.open("rb") as stream:
        count = struct.unpack("<Q", stream.read(8))[0]
        for _ in range(count):
            camera_id, model_id = struct.unpack("<Ii", stream.read(8))
            width, height = struct.unpack("<QQ", stream.read(16))
            name, nparams = MODEL_INFO[model_id]
            params = struct.unpack("<" + "d" * nparams, stream.read(8 * nparams))
            cameras[camera_id] = {
                "model": name,
                "model_id": model_id,
                "width": width,
                "height": height,
                "params": list(params),
            }
    return cameras


def read_images(path):
    images = {}
    with path.open("rb") as stream:
        count = struct.unpack("<Q", stream.read(8))[0]
        for _ in range(count):
            image_id = struct.unpack("<I", stream.read(4))[0]
            qvec = np.array(struct.unpack("<4d", stream.read(32)), dtype=float)
            tvec = np.array(struct.unpack("<3d", stream.read(24)), dtype=float)
            camera_id = struct.unpack("<I", stream.read(4))[0]
            name_bytes = bytearray()
            while True:
                char = stream.read(1)
                if not char or char == b"\0":
                    break
                name_bytes.extend(char)
            name = name_bytes.decode("utf-8")
            num_points = struct.unpack("<Q", stream.read(8))[0]
            stream.seek(num_points * 24, 1)
            images[pathlib.Path(name).stem] = {
                "image_id": image_id,
                "qvec": qvec,
                "tvec": tvec,
                "camera_id": camera_id,
                "name": name,
            }
    return images


def quat_rotation(qvec):
    w, x, y, z = qvec / np.linalg.norm(qvec)
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def intrinsics(camera):
    params = camera["params"]
    model = camera["model"]
    if model in ("SIMPLE_PINHOLE", "SIMPLE_RADIAL", "RADIAL",
                 "SIMPLE_RADIAL_FISHEYE", "RADIAL_FISHEYE"):
        return params[0], params[0], params[1], params[2]
    return params[0], params[1], params[2], params[3]


def distort(x, y, camera):
    params = camera["params"]
    model = camera["model"]
    r2 = x * x + y * y
    r4 = r2 * r2
    r6 = r4 * r2
    if model in ("SIMPLE_PINHOLE", "PINHOLE"):
        return x, y
    if model == "SIMPLE_RADIAL":
        radial = 1 + params[3] * r2
        return x * radial, y * radial
    if model == "RADIAL":
        radial = 1 + params[3] * r2 + params[4] * r4
        return x * radial, y * radial
    if model == "OPENCV":
        k1, k2, p1, p2 = params[4:8]
        radial = 1 + k1 * r2 + k2 * r4
        return (
            x * radial + 2 * p1 * x * y + p2 * (r2 + 2 * x * x),
            y * radial + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y,
        )
    if model == "FULL_OPENCV":
        k1, k2, p1, p2, k3, k4, k5, k6 = params[4:12]
        denominator = 1 + k4 * r2 + k5 * r4 + k6 * r6
        radial = (1 + k1 * r2 + k2 * r4 + k3 * r6) / denominator
        return (
            x * radial + 2 * p1 * x * y + p2 * (r2 + 2 * x * x),
            y * radial + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y,
        )
    raise ValueError(f"Unsupported camera model: {model}")


def inverse_distort(xd, yd, camera):
    x, y = xd, yd
    for _ in range(50):
        x_est, y_est = distort(x, y, camera)
        dx, dy = xd - x_est, yd - y_est
        x += dx
        y += dy
        if dx * dx + dy * dy < 1e-22:
            break
    return x, y


def project(point, image, camera):
    xc = image["R"] @ point + image["tvec"]
    if xc[2] <= 0:
        return None
    fx, fy, cx, cy = intrinsics(camera)
    xd, yd = distort(xc[0] / xc[2], xc[1] / xc[2], camera)
    return np.array([fx * xd + cx, fy * yd + cy])


def triangulate(observations, images, cameras):
    rays = []
    for observation in observations:
        image = images.get(observation["image"])
        if image is None:
            continue
        camera = cameras[image["camera_id"]]
        fx, fy, cx, cy = intrinsics(camera)
        xn, yn = inverse_distort(
            (observation["x"] - cx) / fx,
            (observation["y"] - cy) / fy,
            camera,
        )
        ray = np.array([xn, yn, 1.0])
        ray /= np.linalg.norm(ray)
        direction = image["R"].T @ ray
        center = -image["R"].T @ image["tvec"]
        rays.append((observation, image, camera, center, direction))
    if len(rays) < 2:
        return None
    matrix = np.zeros((3, 3))
    rhs = np.zeros(3)
    for _, _, _, center, direction in rays:
        projector = np.eye(3) - np.outer(direction, direction)
        matrix += projector
        rhs += projector @ center
    if np.linalg.cond(matrix) > 1e12:
        return None
    point = np.linalg.solve(matrix, rhs)
    for _ in range(20):
        residuals = []
        jacobian = []
        epsilon = max(np.linalg.norm(point) * 1e-7, 1e-5)
        for observation, image, camera, _, _ in rays:
            predicted = project(point, image, camera)
            if predicted is None:
                continue
            residuals.extend(predicted - [observation["x"], observation["y"]])
            columns = []
            for axis in range(3):
                offset = np.zeros(3)
                offset[axis] = epsilon
                plus = project(point + offset, image, camera)
                minus = project(point - offset, image, camera)
                columns.append(
                    np.zeros(2) if plus is None or minus is None
                    else (plus - minus) / (2 * epsilon)
                )
            jacobian.extend(np.array(columns).T.tolist())
        residuals = np.asarray(residuals)
        jacobian = np.asarray(jacobian)
        if jacobian.shape[0] != len(residuals) or not len(residuals):
            break
        delta, *_ = np.linalg.lstsq(jacobian, -residuals, rcond=None)
        point += delta
        if np.linalg.norm(delta) < max(np.linalg.norm(point) * 1e-10, 1e-8):
            break
    errors = []
    for observation, image, camera, _, _ in rays:
        predicted = project(point, image, camera)
        if predicted is not None:
            errors.append(float(np.linalg.norm(predicted - [observation["x"], observation["y"]])))
    if not errors:
        return None
    return {
        "xyz": point,
        "observations": len(errors),
        "reprojection_rmse_px": math.sqrt(sum(x * x for x in errors) / len(errors)),
    }


def fit_similarity(source, target):
    source = np.asarray(source, dtype=float)
    target = np.asarray(target, dtype=float)
    source_mean, target_mean = source.mean(axis=0), target.mean(axis=0)
    x, y = source - source_mean, target - target_mean
    u, singular, vt = np.linalg.svd(x.T @ y / len(source))
    correction = np.eye(3)
    correction[2, 2] = np.linalg.det(u @ vt)
    rotation = vt.T @ correction @ u.T
    scale = float(np.sum(singular * np.diag(correction)) / np.sum(x * x) * len(source))
    translation = target_mean - scale * rotation @ source_mean
    return scale, rotation, translation


def summarize(errors):
    values = [entry["error_3d"] for entry in errors.values() if "error_3d" in entry]
    return {
        "evaluated": len(values),
        "missing": len(errors) - len(values),
        "rmse_3d": math.sqrt(sum(value * value for value in values) / len(values))
        if values else None,
        "mean_3d": sum(values) / len(values) if values else None,
        "median_3d": float(np.median(values)) if values else None,
        "max_3d": max(values) if values else None,
    }


def evaluate_surveyed_points(audit, model):
    cameras = read_cameras(model / "cameras.bin")
    images = read_images(model / "images.bin")
    for image in images.values():
        image["R"] = quat_rotation(image["qvec"])
    observations = {
        int(point_id): rows for point_id, rows in audit["2d_observations"].items()
    }
    coordinates = {
        int(point_id): np.asarray(xyz, dtype=float)
        for point_id, xyz in audit["coordinate_points"].items()
    }
    controls = set(audit["control_ids"])
    holdouts = set(audit["holdout_cp_ids"])
    if controls & holdouts:
        raise RuntimeError("Survey control and hold-out IDs overlap")
    triangulated = {
        point_id: triangulate(rows, images, cameras)
        for point_id, rows in observations.items()
    }
    unavailable_controls = [
        point_id for point_id in controls
        if triangulated.get(point_id) is None or point_id not in coordinates
    ]
    if unavailable_controls:
        raise RuntimeError(f"Cannot fit control Sim(3): {unavailable_controls}")
    source = np.array([triangulated[point_id]["xyz"] for point_id in sorted(controls)])
    target = np.array([coordinates[point_id] for point_id in sorted(controls)])
    scale, rotation, translation = fit_similarity(source, target)

    def errors_for(point_ids):
        errors = {}
        for point_id in sorted(point_ids):
            row = triangulated.get(point_id)
            if row is None or point_id not in coordinates:
                errors[str(point_id)] = {"status": "unavailable"}
                continue
            aligned = scale * rotation @ row["xyz"] + translation
            delta = aligned - coordinates[point_id]
            errors[str(point_id)] = {
                "xyz_error_m": delta.tolist(),
                "error_3d": float(np.linalg.norm(delta)),
                "triangulated_reprojection_rmse_px": row["reprojection_rmse_px"],
                "observation_count": row["observations"],
            }
        return errors

    control_errors = errors_for(controls)
    holdout_errors = errors_for(holdouts)
    return {
        "type": "surveyed-ground-points",
        "registered_images": len(images),
        "camera_models": {str(key): value for key, value in cameras.items()},
        "control_ids": sorted(controls),
        "holdout_ids": sorted(holdouts),
        "sim3_fit_controls_only": {
            "scale": scale,
            "rotation": rotation.tolist(),
            "translation": translation.tolist(),
        },
        "control_residuals_m": control_errors,
        "holdout_residuals_m": holdout_errors,
        "holdout_summary_m": summarize(holdout_errors),
        "alignment_policy": "hold-out coordinates are compared only after the control-only Sim(3) is fixed",
    }


def evaluate_dtu_poses(audit, scan_name, model):
    scan = audit[scan_name]
    cameras = read_cameras(model / "cameras.bin")
    images = read_images(model / "images.bin")
    gt_centres = {
        view_id: np.asarray(scan["camera_centres"][view_id - 1], dtype=float)
        for view_id in scan["view_ids"]
    }
    gt_rotations = {
        view_id: np.asarray(scan["world_to_camera_rotations"][view_id - 1], dtype=float)
        for view_id in scan["view_ids"]
    }
    estimated = {}
    for image in images.values():
        match = re.search(r"rect_(\d+)_3_r5000(?:\.[^.]+)?$", image["name"])
        if not match:
            continue
        view_id = int(match.group(1))
        image["R"] = quat_rotation(image["qvec"])
        estimated[view_id] = {
            "centre": -image["R"].T @ image["tvec"],
            "R_world_to_camera": image["R"],
        }
    controls = set(scan["pose_control_view_ids"])
    holdouts = set(scan["pose_holdout_view_ids"])
    if controls & holdouts:
        raise RuntimeError("DTU control and hold-out view IDs overlap")
    missing_controls = sorted(view_id for view_id in controls if view_id not in estimated)
    if missing_controls:
        raise RuntimeError(f"Cannot align DTU camera poses; missing controls {missing_controls}")
    ordered_controls = sorted(controls)
    source = np.array([estimated[view_id]["centre"] for view_id in ordered_controls])
    target = np.array([gt_centres[view_id] for view_id in ordered_controls])
    scale, rotation, translation = fit_similarity(source, target)

    def rotation_error(predicted, reference):
        relative = predicted @ reference.T
        cosine = np.clip((np.trace(relative) - 1.0) / 2.0, -1.0, 1.0)
        return math.degrees(math.acos(cosine))

    def errors_for(view_ids):
        result = {}
        for view_id in sorted(view_ids):
            if view_id not in estimated:
                result[str(view_id)] = {"status": "unregistered"}
                continue
            camera = estimated[view_id]
            predicted_centre = scale * rotation @ camera["centre"] + translation
            delta = predicted_centre - gt_centres[view_id]
            # X_gt = s Q X_sfm + t, so R_gt,pred = R_sfm Q^T.
            predicted_rotation = camera["R_world_to_camera"] @ rotation.T
            result[str(view_id)] = {
                "position_error": float(np.linalg.norm(delta)),
                "position_error_xyz": delta.tolist(),
                "rotation_error_deg": rotation_error(
                    predicted_rotation, gt_rotations[view_id]
                ),
            }
        return result

    control_errors = errors_for(controls)
    holdout_errors = errors_for(holdouts)
    position_only = {
        key: {"error_3d": value["position_error"]}
        for key, value in holdout_errors.items()
        if "position_error" in value
    }
    angle_values = [
        value["rotation_error_deg"] for value in holdout_errors.values()
        if "rotation_error_deg" in value
    ]
    pos_summary = summarize(position_only)
    return {
        "type": "DTU-camera-pose-ground-truth",
        "scan": scan_name,
        "registered_images": len(images),
        "camera_models": {str(key): value for key, value in cameras.items()},
        "control_view_ids": sorted(controls),
        "holdout_view_ids": sorted(holdouts),
        "sim3_fit_controls_only": {
            "scale": scale,
            "rotation": rotation.tolist(),
            "translation": translation.tolist(),
        },
        "control_pose_residuals": control_errors,
        "holdout_pose_residuals": holdout_errors,
        "holdout_position_summary": {
            key: value for key, value in pos_summary.items()
        },
        "holdout_rotation_summary_deg": {
            "evaluated": len(angle_values),
            "missing": len(holdouts) - len(angle_values),
            "mean": float(np.mean(angle_values)) if angle_values else None,
            "median": float(np.median(angle_values)) if angle_values else None,
            "max": float(np.max(angle_values)) if angle_values else None,
        },
        "alignment_policy": (
            "camera-center Sim(3) fit on the eight designated control views only; "
            "hold-out positions and orientations are evaluated after fit"
        ),
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--audit", required=True, type=pathlib.Path)
    parser.add_argument("--model", required=True, type=pathlib.Path)
    parser.add_argument("--kind", choices=("surveyed", "dtu"), required=True)
    parser.add_argument("--scan")
    parser.add_argument("--output", required=True, type=pathlib.Path)
    args = parser.parse_args()
    audit = json.loads(args.audit.read_text())
    if args.kind == "surveyed":
        result = evaluate_surveyed_points(
            audit, args.model
        )
    else:
        if not args.scan:
            parser.error("--scan is required for DTU")
        result = evaluate_dtu_poses(audit, args.scan, args.model)
    args.output.write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
