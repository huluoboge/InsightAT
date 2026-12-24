#!/usr/bin/env python3
"""Reference reader and objective evaluator for InsightAT BA snapshots (problem.isat_ba, schema v2).

Only depends on numpy. The evaluator uses nothing but the file contents, which is the
point of the format: see docs/design/ba-snapshot.md.

Usage:
  python3 scripts/isat_ba_snapshot.py <problem.isat_ba | case_dir | snapshot_root> [--limit N]

For each snapshot prints sizes, the objective RMSE at the initial state and, when a reference
solution is stored, the stored reference RMSE next to the value recomputed from the file.
"""

import argparse
import json
import math
import struct
import sys
from pathlib import Path

import numpy as np

IDC_MAGIC = 0x54415349  # "ISAT" little-endian
FIX_ALL = (1 << 10) - 1
MODEL_BROWN = 0
MODEL_FISHEYE = 1
MODEL_EQUIRECT = 2


def _pad_intrinsics(values):
    values = np.asarray(values, dtype=np.float64)
    if values.ndim != 2:
        raise ValueError("intrinsics values must be 2-D")
    if values.shape[1] == 10:
        return values
    if values.shape[1] == 9:
        return np.concatenate([values, np.zeros((values.shape[0], 1), dtype=np.float64)], axis=1)
    raise ValueError(f"unsupported intrinsics column count {values.shape[1]}")


def read_idc(path):
    """Return (descriptor, {blob_name: ndarray}). All numbers are little-endian."""
    data = Path(path).read_bytes()
    magic, version, json_size = struct.unpack_from("<IIQ", data, 0)
    if magic != IDC_MAGIC or version != 1:
        raise ValueError(f"{path}: not an IDC v1 container")
    header = 16 + json_size
    descriptor = json.loads(data[16:header].decode("utf-8"))
    payload = header + (8 - header % 8) % 8
    blobs = {}
    for blob in descriptor.get("blobs", []):
        dtype = np.dtype(blob["dtype"]).newbyteorder("<")
        shape = tuple(blob["shape"])
        start = payload + int(blob["offset"])
        count = int(np.prod(shape)) if shape else 0
        blobs[blob["name"]] = np.frombuffer(data, dtype=dtype, count=count, offset=start).reshape(shape)
    return descriptor, blobs


def load(path):
    path = Path(path)
    if path.is_dir():
        path = path / "problem.isat_ba"
    desc, b = read_idc(path)
    if desc.get("format") != "isat_ba_problem" or desc.get("schema_version") != 2:
        raise ValueError(f"{path}: expected isat_ba_problem schema_version 2")
    n_cam = int(desc["variables"]["intrinsics"]["count"])
    models = b.get("variables/intrinsics/camera_model")
    theta_max = b.get("variables/intrinsics/theta_max")
    image_size = b.get("variables/intrinsics/image_size")
    snap = {
        "path": str(path),
        "meta": desc,
        "intrinsics": _pad_intrinsics(b["variables/intrinsics/values"]),  # (C,10) ... k4
        "camera_model": (np.zeros(n_cam, dtype=np.uint8) if models is None
                         else np.asarray(models, dtype=np.uint8).reshape(-1)),
        "theta_max": (np.zeros(n_cam, dtype=np.float64) if theta_max is None
                      else np.asarray(theta_max, dtype=np.float64).reshape(-1)),
        "image_size": (np.zeros((n_cam, 2), dtype=np.int32) if image_size is None
                       else np.asarray(image_size, dtype=np.int32).reshape(-1, 2)),
        "intrinsics_fixed_mask": b["variables/intrinsics/fixed_mask"],
        "intrinsics_lower": _pad_intrinsics(b["variables/intrinsics/lower"]),
        "intrinsics_upper": _pad_intrinsics(b["variables/intrinsics/upper"]),
        "R": b["variables/poses/rotation"],               # (N,3,3) x_cam = R (X - C)
        "C": b["variables/poses/center"],
        "pose_fixed": b["variables/poses/fixed"].astype(bool),
        "X": b["variables/points/xyz"],
        "point_fixed": b["variables/points/fixed"].astype(bool),
        "reproj_vars": b["factors/reprojection/variables"],   # (M,3) intrinsics, pose, point
        "reproj_uv": b["factors/reprojection/measurement"],
        "reproj_sigma": b["factors/reprojection/sigma_px"],
        "huber_delta": desc["factors"]["reprojection"]["loss"]["delta"],
        "focal_vars": b["factors/focal_prior/variables"].reshape(-1),
        "focal_values": b["factors/focal_prior/values"].reshape(-1, 2),   # target_fx, weight
        "dist_vars": b["factors/center_distance_prior/variables"].reshape(-1, 2),
        "dist_values": b["factors/center_distance_prior/values"].reshape(-1, 2),  # distance, weight
        "tik_lambda": desc["factors"]["tikhonov_pose"]["lambda"],
        "tik_poses": b["factors/tikhonov_pose/variables"].reshape(-1),
        "tik_intrinsics": b["factors/tikhonov_intrinsics/variables"].reshape(-1),
    }
    if desc.get("reference_present"):
        snap["reference"] = {
            "intrinsics": _pad_intrinsics(b["reference/intrinsics/values"]),
            "R": b["reference/poses/rotation"],
            "C": b["reference/poses/center"],
            "X": b["reference/points/xyz"],
            "rmse_px": desc["reference"]["rmse_px"],
            "num_residuals": desc["reference"]["num_residuals"],
        }
    return snap


def _project_brown(K, Xc):
    fx, aspect, cx, cy, k1, k2, k3, p1, p2 = K[:, :9].T
    x = Xc[:, 0] / Xc[:, 2]
    y = Xc[:, 1] / Xc[:, 2]
    r2 = x * x + y * y
    radial = 1.0 + k1 * r2 + k2 * r2 * r2 + k3 * r2 * r2 * r2
    dx = x * radial + 2.0 * p2 * x * y + p1 * (r2 + 2.0 * x * x)
    dy = y * radial + 2.0 * p1 * x * y + p2 * (r2 + 2.0 * y * y)
    return np.stack([fx * dx + cx, aspect * fx * dy + cy], axis=1)


def _project_fisheye(K, Xc):
    fx, aspect, cx, cy, k1, k2, k3, _p1, _p2, k4 = K.T
    x, y, z = Xc[:, 0], Xc[:, 1], Xc[:, 2]
    rho = np.hypot(x, y)
    theta = np.arctan2(rho, z)
    t2 = theta * theta
    theta_d = theta * (1.0 + k1 * t2 + k2 * t2 * t2 + k3 * t2 * t2 * t2 + k4 * t2 * t2 * t2 * t2)
    scale = np.ones_like(rho)
    nonzero = rho > 1e-12
    scale[nonzero] = theta_d[nonzero] / rho[nonzero]
    return np.stack([fx * scale * x + cx, aspect * fx * scale * y + cy], axis=1)


def _project_equirect(K, Xc, image_size):
    width = float(image_size[0]) if image_size[0] > 0 else 1.0
    height = float(image_size[1]) if image_size[1] > 0 else 1.0
    lon = np.arctan2(Xc[:, 0], Xc[:, 2])
    lat = np.arctan2(-Xc[:, 1], np.hypot(Xc[:, 0], Xc[:, 2]))
    u = (lon / (2.0 * math.pi) + 0.5) * width
    v = (0.5 - lat / math.pi) * height
    return np.stack([u, v], axis=1)


def project(K, R, C, X, models=None, image_size=None):
    """Pixel projection, one row per factor. K rows are 10-parameter BA blocks."""
    Xc = np.einsum("nij,nj->ni", R, X - C)
    n = K.shape[0]
    if models is None:
        models = np.zeros(n, dtype=np.uint8)
    if image_size is None:
        image_size = np.zeros((n, 2), dtype=np.int32)
    out = np.zeros((n, 2), dtype=np.float64)
    for model in (MODEL_BROWN, MODEL_FISHEYE, MODEL_EQUIRECT):
        idx = np.nonzero(models == model)[0]
        if idx.size == 0:
            continue
        if model == MODEL_FISHEYE:
            out[idx] = _project_fisheye(K[idx], Xc[idx])
        elif model == MODEL_EQUIRECT:
            for i in idx:
                out[i] = _project_equirect(K[i], Xc[i:i + 1], image_size[i])[0]
        else:
            out[idx] = _project_brown(K[idx], Xc[idx])
    unknown = np.nonzero((models != MODEL_BROWN) & (models != MODEL_FISHEYE) &
                         (models != MODEL_EQUIRECT))[0]
    if unknown.size:
        raise ValueError(f"unsupported camera model {int(models[unknown[0]])}")
    return out


def quat_xyzw(R):
    """Eigen::Quaterniond(R) as [qx, qy, qz, qw] (used by tikhonov_pose)."""
    t = np.trace(R)
    if t > 0:
        s = math.sqrt(t + 1.0)
        w = 0.5 * s
        s = 0.5 / s
        return np.array([(R[2, 1] - R[1, 2]) * s, (R[0, 2] - R[2, 0]) * s, (R[1, 0] - R[0, 1]) * s, w])
    i = int(np.argmax(np.diag(R)))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = math.sqrt(R[i, i] - R[j, j] - R[k, k] + 1.0)
    q = np.zeros(4)
    q[i] = 0.5 * s
    s = 0.5 / s
    q[3] = (R[k, j] - R[j, k]) * s
    q[j] = (R[j, i] + R[i, j]) * s
    q[k] = (R[k, i] + R[i, k]) * s
    return q


def objective(s, state):
    """Return (objective, total residual dimension) of `state`; priors are centred on the file's variables."""
    K, R, C, X = state["intrinsics"], state["R"], state["C"], state["X"]
    ci, pi, xi = s["reproj_vars"].T
    models = s["camera_model"][ci]
    sizes = s["image_size"][ci]
    r = (project(K[ci], R[pi], C[pi], X[xi], models, sizes) - s["reproj_uv"]) / s["reproj_sigma"][:, None]
    sq = np.sum(r * r, axis=1)
    d = s["huber_delta"]
    cost = 0.5 * float(np.sum(np.where(sq <= d * d, sq, 2.0 * d * np.sqrt(sq) - d * d)))
    dim = 2 * len(sq)

    for c, (target, w) in zip(s["focal_vars"], s["focal_values"]):
        res = math.sqrt(w) * (K[c, 0] - target)
        cost += 0.5 * res * res
        dim += 1

    for (a, b), (dist, w) in zip(s["dist_vars"], s["dist_values"]):
        res = math.sqrt(w) * (np.linalg.norm(C[a] - C[b]) - dist) / dist
        cost += 0.5 * res * res
        dim += 1

    lam = s["tik_lambda"]
    for i in s["tik_poses"]:
        q0 = quat_xyzw(s["R"][i])
        q = quat_xyzw(R[i])
        if np.dot(q, q0) < 0:
            q = -q
        diff = np.concatenate([q - q0, C[i] - s["C"][i]])
        cost += 0.5 * lam * float(diff @ diff)
        dim += 7
    for c in s["tik_intrinsics"]:
        diff = K[c] - s["intrinsics"][c]
        cost += 0.5 * lam * float(diff @ diff)
        dim += 10
    return cost, dim


def rmse(cost, dim):
    return math.sqrt(2.0 * cost / max(dim, 1))


def summarize(s):
    m = s["meta"]
    free_intr = int(np.sum(s["intrinsics_fixed_mask"] != FIX_ALL))
    line = (f"{m.get('snapshot_id', '?'):>10} {m.get('problem_kind', '?'):<18} "
            f"poses={len(s['R'])}(fixed {int(s['pose_fixed'].sum())}) "
            f"points={len(s['X'])}(fixed {int(s['point_fixed'].sum())}) "
            f"reproj={len(s['reproj_vars'])} free_cams={free_intr} "
            f"rmse_initial={rmse(*objective(s, s)):.4f}")
    ref = s.get("reference")
    if ref:
        cost, dim = objective(s, ref)
        line += (f" ref_rmse={ref['rmse_px']:.6f} recomputed={rmse(cost, dim):.6f}"
                 f" dim={dim}/{ref['num_residuals']}")
    return line


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    parser.add_argument("path")
    parser.add_argument("--limit", type=int, default=0)
    args = parser.parse_args()
    root = Path(args.path)
    files = [root] if root.is_file() else sorted(root.rglob("problem.isat_ba"))
    if args.limit > 0:
        files = files[:args.limit]
    if not files:
        print(f"no problem.isat_ba under {root}", file=sys.stderr)
        return 1
    for f in files:
        print(summarize(load(f)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
