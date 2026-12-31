"""Summarize scene.py runs, matching ground truth by filename even for reversed inputs."""
import argparse
import csv
import hashlib
import json
import re
import sys
from pathlib import Path

import numpy as np


def read(path):
    return json.loads(path.read_text())


def errors(poses, truth):
    # Row-vector Sim(3), reflection forbidden. The scene has identity ground truth rotations.
    xyz = np.array([p["C"] for p in poses])
    xyz -= xyz.mean(axis=0)
    target = truth - truth.mean(axis=0)
    u, _, vt = np.linalg.svd(xyz.T @ target)
    rotation = u @ np.diag([1, 1, np.linalg.det(u @ vt)]) @ vt
    aligned = xyz @ rotation
    aligned *= (aligned * target).sum() / (aligned ** 2).sum()
    rmse = 1000 * np.sqrt(np.mean(np.sum((aligned - target) ** 2, axis=1)))
    rotations = np.array([p["R"] for p in poses]).reshape(-1, 3, 3) @ rotation
    cosines = (np.trace(rotations, axis1=1, axis2=2) - 1) / 2
    degrees = np.degrees(np.arccos(np.clip(cosines, -1, 1)))
    return rmse, np.sqrt(np.mean(degrees ** 2))


def evaluate(work):
    scene = work.parent
    frames = read(scene / "images/frames.json")["frames"]
    centers = {f["path"]: f["center"] for f in frames}
    images = read(work / "images_all.json")["images"]
    truth = np.array([centers[Path(i["path"]).name] for i in images])
    sfm = work / "incremental_sfm"
    initial = read(sfm / "final_refinement/checkpoint/checkpoint.json")["poses"]
    final = sorted(read(sfm / "poses.json")["poses"], key=lambda p: p["image_index"])
    if (not all(p["registered"] for p in initial) or len(initial) != len(frames)
            or [p["image_index"] for p in final] != list(range(len(frames)))):
        raise ValueError(f"incomplete registration in {work}")
    pairs = read(work / "match/pairs_retrieve.json")["pairs"]
    timing = read(work / "sfm_timing.json")
    rss = int(re.search(r"Maximum resident set size \(kbytes\): (\d+)",
                        work.with_suffix(".log").read_text()).group(1))
    row = dict(model=scene.name, run=work.name, registered=len(final), candidates=len(pairs),
               verified=len(read(work / "geo/pairs.json")["pairs"]), rss_kib=rss,
               seconds=round(timing["total_s"], 4))
    for label, poses in (("pre", initial), ("post", final)):
        mm, deg = errors(poses, truth)
        row[label + "_mm"] = round(mm, 6)
        row[label + "_deg"] = round(deg, 6)
    for step in timing["steps"]:
        key = step["step"] + "_s"
        row[key] = round(row.get(key, 0) + step["elapsed_s"], 4)
    return row


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    root = parser.parse_args().root
    results = []
    for model in ("brown", "opencv_fisheye"):
        scene = root / model
        digest = hashlib.sha256()
        for path in [scene / "camera.json", *sorted((scene / "images").iterdir())]:
            digest.update(path.read_bytes())
        print(model, digest.hexdigest(), file=sys.stderr)
        for mode in ("full", "temporal", "retrieval"):
            for repeat in range(1, 4):
                work = scene / f"{mode}{repeat}"
                if repeat == 1 and not work.exists():
                    work = scene / mode
                results.append(evaluate(work))
    writer = csv.DictWriter(sys.stdout, dict.fromkeys(k for row in results for k in row),
                            lineterminator="\n")
    writer.writeheader()
    writer.writerows(results)
