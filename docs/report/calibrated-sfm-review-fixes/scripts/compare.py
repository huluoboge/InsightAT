#!/usr/bin/env python3
"""Evaluate shared-feature runs and compare intermediate and final reconstruction data."""
import hashlib
import json
import shutil
import struct
import subprocess
import sys
from pathlib import Path

import numpy as np

from experiments import F, P, R, SOURCES, VERSIONS, env, load, read_idc, save, sha

sys.path.insert(0, str(P))
import evaluate


def digest(data):
    return hashlib.sha256(data).hexdigest()


def directory_content(path, suffixes):
    out = {}
    if not path.exists():
        return out
    for p in sorted(path.rglob("*")):
        if p.is_file() and p.suffix in suffixes:
            meta, blobs = read_idc(p)
            out[str(p.relative_to(path))] = {
                name: digest(data) for name, data in sorted(blobs.items())
            }
    return out


def compare_maps(a, b):
    keys = sorted(set(a) | set(b))
    different = [k for k in keys if a.get(k) != b.get(k)]
    return dict(equal=not different, first_files=len(a), second_files=len(b),
                different_files=len(different), different=different[:30])


def compare_runs(a, b):
    wa, wb = a / "work", b / "work"
    result = {}
    for name, suffixes in [
        ("match", {".isat_match"}),
        ("geo", {".isat_geo", ".isat_geopack"}),
        ("tracks", {".isat_tracks"}),
    ]:
        result[name] = compare_maps(
            directory_content(wa / name, suffixes), directory_content(wb / name, suffixes)
        )
    pa = a / "run-snapshot/incremental_sfm/poses.json"
    pb = b / "run-snapshot/incremental_sfm/poses.json"
    if pa.exists() and pb.exists():
        ja, jb = load(pa), load(pb)
        qa = {p["image_index"]: p for p in ja["poses"] if p.get("registered", True)}
        qb = {p["image_index"]: p for p in jb["poses"] if p.get("registered", True)}
        common = sorted(set(qa) & set(qb))
        result["poses"] = dict(
            same_registered_images=set(qa) == set(qb),
            registered_first=len(qa),
            registered_second=len(qb),
            max_center_difference=max(
                (float(np.max(np.abs(np.array(qa[i]["C"]) - np.array(qb[i]["C"])))) for i in common),
                default=None,
            ),
            max_rotation_difference=max(
                (float(np.max(np.abs(np.array(qa[i]["R"]) - np.array(qb[i]["R"])))) for i in common),
                default=None,
            ),
        )
        keys = ["fx", "fy", "cx", "cy", "k1", "k2", "k3", "k4", "p1", "p2"]
        result["cameras"] = dict(
            first=[{k: c.get(k, 0) for k in keys} for c in ja["cameras"]],
            second=[{k: c.get(k, 0) for k in keys} for c in jb["cameras"]],
        )
        if len(ja["cameras"]) == len(jb["cameras"]):
            result["cameras"]["max_parameter_difference"] = max(
                (
                    abs(float(x.get(k, 0)) - float(y.get(k, 0)))
                    for x, y in zip(ja["cameras"], jb["cameras"])
                    for k in keys
                ),
                default=0.0,
            )
    ca = a / "run-snapshot/incremental_sfm/colmap/sparse/0"
    cb = b / "run-snapshot/incremental_sfm/colmap/sparse/0"
    if ca.exists() and cb.exists():
        result["colmap_identical"] = {
            name: (ca / name).exists()
            and (cb / name).exists()
            and (ca / name).read_bytes() == (cb / name).read_bytes()
            for name in ["cameras.bin", "images.bin", "points3D.bin"]
        }
        xa = evaluate.read_points(ca / "points3D.bin")[1]
        xb = evaluate.read_points(cb / "points3D.bin")[1]
        result["points"] = dict(
            first=len(xa),
            second=len(xb),
            max_difference=float(np.max(np.abs(xa - xb)))
            if xa.shape == xb.shape and xa.size
            else None,
        )
    return result


def seed_results(work):
    out = []
    root = work / "seed_eval_all"
    if not root.exists():
        return out
    for p in sorted(root.glob("*.json")) + sorted(root.glob("*/*.json")):
        if p.name in ("poses.json", "run_config.json"):
            continue
        try:
            data = load(p)
        except Exception:
            continue
        out.append(dict(file=str(p.relative_to(work)), data=data))
    candidates = {}
    for p in sorted(root.iterdir()):
        if not p.is_dir():
            continue
        item = {}
        poses = p / "poses.json"
        if poses.exists():
            item["registered"] = sum(
                q.get("registered", True) for q in load(poses)["poses"]
            )
        points = p / "colmap/sparse/0/points3D.bin"
        if points.exists():
            item["colmap_points"] = struct.unpack("<Q", points.read_bytes()[:8])[0]
        bundle = p / "bundler/bundle.out"
        if bundle.exists():
            lines = bundle.read_text().splitlines()
            if len(lines) > 1:
                item["bundler_points"] = int(lines[1].split()[1])
        if item:
            candidates[p.name] = item
    return dict(candidates=candidates, reports=out)


def command(version, args, log=None):
    p = subprocess.run(
        [str(x) for x in args], env=env(version), text=True,
        stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=600,
    )
    rec = dict(command=[str(x) for x in args], exit_code=p.returncode)
    if log:
        Path(log).parent.mkdir(parents=True, exist_ok=True)
        Path(log).write_text(p.stdout + "\n" + p.stderr)
    if p.returncode:
        rec["error"] = "\n".join(p.stderr.splitlines()[-12:])
    return rec


def read_colmap_cameras(path):
    # COLMAP binary camera models used by the undistortion exporter.
    counts = {0: 3, 1: 4, 2: 4, 3: 5, 4: 8}
    data = Path(path).read_bytes()
    n = struct.unpack_from("<Q", data, 0)[0]
    off = 8
    cameras = {}
    for _ in range(n):
        cid, model, w, h = struct.unpack_from("<iiQQ", data, off)
        off += 24
        if model not in counts:
            return None
        k = counts[model]
        params = struct.unpack_from("<" + "d" * k, data, off)
        off += 8 * k
        cameras[cid] = dict(model=model, width=w, height=h, params=list(params))
    return cameras


def exported_errors(sparse):
    sparse = Path(sparse)
    if not (sparse / "points3D.bin").exists():
        return None
    ids, xyz, errors = evaluate.read_points(sparse / "points3D.bin")
    return dict(
        points=int(len(ids)),
        stored_error_px=evaluate.stats(errors[np.isfinite(errors)]),
        nonfinite_errors=int(np.sum(~np.isfinite(errors))),
    )


def recompute_export(sparse):
    """Recompute mean per-point error from exported COLMAP cameras, images and points."""
    sparse = Path(sparse)
    cams = read_colmap_cameras(sparse / "cameras.bin")
    if cams is None:
        return None
    data = (sparse / "images.bin").read_bytes()
    n = struct.unpack_from("<Q", data, 0)[0]
    off = 8
    images = []
    for _ in range(n):
        v = struct.unpack_from("<idddddddi", data, off)
        off += 64
        end = data.index(b"\0", off)
        off = end + 1
        count = struct.unpack_from("<Q", data, off)[0]
        off += 8
        dt = np.dtype([("x", "<f8"), ("y", "<f8"), ("id", "<i8")])
        pts = np.frombuffer(data, dtype=dt, count=count, offset=off)
        off += 24 * count
        w, x, y, z = v[1:5]
        rot = np.array([
            [1 - 2*y*y - 2*z*z, 2*x*y - 2*z*w, 2*x*z + 2*y*w],
            [2*x*y + 2*z*w, 1 - 2*x*x - 2*z*z, 2*y*z - 2*x*w],
            [2*x*z - 2*y*w, 2*y*z + 2*x*w, 1 - 2*x*x - 2*y*y],
        ])
        images.append((rot, np.array(v[5:8]), v[8], pts))
    ids, xyz, errors = evaluate.read_points(sparse / "points3D.bin")
    order = np.argsort(ids)
    sums = np.zeros(len(ids))
    counts = np.zeros(len(ids))
    nonfinite = 0
    for rot, t, cid, pts in images:
        pts = pts[pts["id"] >= 0]
        idx = order[np.searchsorted(ids[order], pts["id"])]
        c = cams[cid]
        X = xyz[idx] @ rot.T + t
        if c["model"] != 1:
            return None
        fx, fy, cx, cy = c["params"]
        with np.errstate(divide="ignore", invalid="ignore"):
            u = fx * X[:, 0] / X[:, 2] + cx
            v = fy * X[:, 1] / X[:, 2] + cy
        e = np.hypot(u - pts["x"], v - pts["y"])
        ok = np.isfinite(e)
        nonfinite += int(np.sum(~ok))
        np.add.at(sums, idx[ok], e[ok])
        np.add.at(counts, idx[ok], 1)
    mean = sums[counts > 0] / counts[counts > 0]
    return dict(
        recomputed_error_px=evaluate.stats(mean),
        nonfinite_observations=nonfinite,
        max_stored_difference_px=float(np.max(np.abs(errors[counts > 0] - mean)))
        if len(mean) else None,
    )


def main():
    subprocess.run([sys.executable, str(P / "evaluate.py"), str(F)], check=True,
                   stdout=subprocess.DEVNULL)
    comparisons = {}
    seeds = {}
    for ds in SOURCES:
        root = F / "runs" / ds
        if not root.exists():
            continue
        for out in sorted(root.iterdir()):
            if (out / "run.json").exists():
                seeds[f"{ds}/{out.name}"] = seed_results(out / "work")
        for out in sorted(root.iterdir()):
            if not (out / "run.json").exists():
                continue
            version, variant = out.name.split("--")
            if version == "fixed":
                continue
            fixed = root / f"fixed--{variant}"
            if (fixed / "run.json").exists():
                comparisons[f"{ds}/{variant}/{version}->fixed"] = compare_runs(out, fixed)
    save(F / "comparisons.json", comparisons)
    save(F / "seed-evaluation.json", seeds)


if __name__ == "__main__":
    main()
