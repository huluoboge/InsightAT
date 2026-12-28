#!/usr/bin/env python3
"""Compare standalone geometry, tracking, focal estimation, export and retrieval."""
import copy
import itertools
import shutil
import sys
from pathlib import Path

import numpy as np

from compare import command, compare_maps, directory_content, exported_errors, recompute_export
from experiments import F, P, VERSIONS, load, read_idc, save

OUT = F / "standalone"


def project_with_calibration(ds, work, distorted=True):
    project = load(work / "images_all.json")
    cameras = load(P / "data" / ds / "cameras.json")["cameras"]
    result = []
    for c in cameras:
        x = {k: c[k] for k in ["camera_model", "width", "height", "fx", "fy", "cx", "cy"]}
        d = dict(c["distortion"])
        if c["camera_model"] == "brown":
            d["p1"], d["p2"] = d.get("p2", 0), d.get("p1", 0)
        for k in ["k1", "k2", "k3", "k4", "p1", "p2"]:
            x[k] = d.get(k, 0) if distorted else 0.0
        x["parameter_source"] = "user"
        x["allow_refinement"] = False
        result.append(x)
    project = copy.deepcopy(project)
    project["cameras"] = result
    return project


def geometry():
    results = {}
    cases = [
        ("eth3d-office", "cpu", False),
        ("eth3d-office", "gpu", False),
        ("euroc-v1-01", "cpu", False),
        ("euroc-v1-01", "gpu", False),
        ("euroc-v1-01", "cpu", True),
        ("euroc-v1-01", "gpu", True),
    ]
    for ds, backend, distorted in cases:
        name = f"{ds}-{'distorted' if distorted else 'pinhole'}-{backend}"
        work = F / "runs" / ds / "main--default-unseeded/work"
        root = OUT / name
        if root.exists():
            shutil.rmtree(root)
        root.mkdir(parents=True)
        project = project_with_calibration(ds, work, distorted)
        save(root / "images.json", project)
        pairs = []
        for p in sorted((work / "match").glob("*.isat_match")):
            i, j = map(int, p.stem.split("_"))
            pairs.append(dict(image1_index=i, image2_index=j))
        save(root / "pairs.json", dict(pairs=pairs))
        case = dict(input_pairs=len(pairs), versions={})
        variants = [(v, v) for v in ["main", "before", "fixed"]]
        if distorted and backend == "cpu":
            variants.append(("fixed-optional", "fixed"))
        for label, version in variants:
            d = root / label
            d.mkdir()
            b = VERSIONS[version]
            args = [
                b / "isat_geo", "-i", root / "pairs.json", "-m", work / "match",
                "-o", d / "geo", "-l", root / "images.json", "--backend", backend,
                "--output-format", "geo", "--twoview", "-j", 4,
            ]
            if label == "fixed-optional":
                args.append("--undistorted-fundamental")
            r = dict(geometry=command(version, args, d / "geo.log"))
            r["tracks"] = command(
                version,
                [b / "isat_tracks", "-i", d / "geo/pairs.json", "-m", work / "match",
                 "-g", d / "geo", "-l", root / "images.json", "-o", d / "tracks.isat_tracks"],
                d / "tracks.log",
            )
            r["focal"] = command(
                version,
                [b / "isat_focal_from_geo", "-p", root / "images.json", "-g", d / "geo",
                 "-o", d / "focal.json", "-j", 4],
                d / "focal.log",
            )
            counts = dict(files=0, fundamental_inliers=0, essential_inliers=0,
                          stable_two_view=0, calibrated_fundamental=0)
            for p in (d / "geo").glob("*.isat_geo"):
                m, blobs = read_idc(p)
                counts["files"] += 1
                counts["fundamental_inliers"] += sum(blobs.get("F_inliers", b""))
                counts["essential_inliers"] += sum(blobs.get("E_inliers", b""))
                counts["stable_two_view"] += int(bool(m.get("twoview", {}).get("stable", False)))
                counts["calibrated_fundamental"] += int(
                    bool(m.get("geometry", {}).get("F", {}).get("calibrated", False))
                )
            r["counts"] = counts
            if (d / "tracks.isat_tracks").exists():
                m, _ = read_idc(d / "tracks.isat_tracks")
                r["track_counts"] = dict(tracks=m["num_tracks"], observations=m["num_observations"])
            if (d / "focal.json").exists():
                r["focal_px"] = [c["fx"] for c in load(d / "focal.json")["cameras"]]
            case["versions"][label] = r
            print(name, label, r["geometry"]["exit_code"], counts, r.get("track_counts"),
                  r.get("focal_px"), flush=True)
        case["comparisons"] = {}
        for a, b in [("main", "before"), ("main", "fixed")]:
            da, db = root / a, root / b
            ga = directory_content(da / "geo", {".isat_geo"})
            gb = directory_content(db / "geo", {".isat_geo"})
            comp = dict(geometry=compare_maps(ga, gb))
            ta, tb = da / "tracks.isat_tracks", db / "tracks.isat_tracks"
            if ta.exists() and tb.exists():
                ma, ba = read_idc(ta)
                mb, bb = read_idc(tb)
                comp["track_blobs_equal"] = {
                    k: ba.get(k) == bb.get(k)
                    for k in sorted(set(ba) | set(bb))
                }
                comp["view_graph_equal"] = ma.get("view_graph_pairs") == mb.get("view_graph_pairs")
            case["comparisons"][f"{a}->{b}"] = comp
        results[name] = case
        save(F / "standalone-geometry.json", results)


def exports():
    results = {}
    for ds in ["eth3d-office", "euroc-v1-01", "tumvi-room1"]:
        # Use one identical reconstruction for every exporter.
        src = P / "runs" / ds / "calibrated/work"
        sfm = src / "incremental_sfm"
        project = load(src / "images_all.json")
        poses = load(sfm / "poses.json")
        root = OUT / f"export-{ds}"
        if root.exists():
            shutil.rmtree(root)
        root.mkdir(parents=True)
        project["cameras"] = poses["cameras"]
        save(root / "images.json", project)
        results[ds] = {}
        for version in ["main", "before", "fixed"]:
            d = root / version
            args = [
                VERSIONS[version] / "isat_undistort", "-p", root / "images.json",
                "-j", sfm / "poses.json", "-t", sfm / "tracks.isat_tracks",
                "-o", d, "--binary", "-f", src / "feat",
            ]
            if ds == "tumvi-room1":
                args.append("--full-frame-pinhole")
            r = command(version, args, root / f"{version}.log")
            sparse = d / "colmap/sparse/0"
            if r["exit_code"] == 0:
                r.update(exported_errors(sparse) or {})
                r.update(recompute_export(sparse) or {})
            results[ds][version] = r
            print("export", ds, version, {k: r.get(k) for k in
                  ["exit_code", "points", "stored_error_px", "recomputed_error_px"]}, flush=True)
            # Remove exported images after recording statistics.
            if d.exists():
                for p in d.rglob("*"):
                    if p.is_file() and p.suffix.lower() in {".jpg", ".png", ".jpeg"}:
                        p.unlink()
        save(F / "standalone-export.json", results)


def retrieval():
    results = {}
    for ds in ["eth3d-office", "tumvi-room1", "tumvi-mixed"]:
        variant = "default" if ds == "eth3d-office" else "calibrated"
        src = P / "runs" / ds / variant / "work"
        root = OUT / f"retrieval-{ds}"
        if root.exists():
            shutil.rmtree(root)
        root.mkdir(parents=True)
        results[ds] = {}
        for version in ["before", "fixed"]:
            d = root / version
            d.mkdir()
            args = [
                VERSIONS[version] / "isat_retrieval_match",
                "-l", src / "images_all.json", "-f", F / "features" / ds / "feat",
                "-w", d / "work", "-o", d / "pairs.json",
                "--match-impl", "cascade", "--threads", 4, "-k", 0,
            ]
            r = command(version, args, d / "retrieval.log")
            log = (d / "retrieval.log").read_text(errors="replace")
            r["routing"] = [
                line for line in log.splitlines()
                if "Geometry backend" in line or ("RUN:" in line and "isat_geo" in line)
            ]
            verified = d / "work/geo/pairs.json"
            if verified.exists():
                r["verified_pairs"] = len(load(verified)["pairs"])
            if (d / "pairs.json").exists():
                r["final_pairs"] = len(load(d / "pairs.json")["pairs"])
            results[ds][version] = r
            print("retrieval", ds, version, r["exit_code"], r.get("verified_pairs"), flush=True)
        save(F / "standalone-retrieval.json", results)


if __name__ == "__main__":
    OUT.mkdir(exist_ok=True)
    for name in sys.argv[1:] or ["geometry", "exports", "retrieval"]:
        globals()[name]()
