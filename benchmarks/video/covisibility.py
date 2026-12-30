"""Report shared landmarks between consecutive keyframes of a video_global model."""
import argparse
import csv
from pathlib import Path

import cv2
import numpy as np


def edges(work):
    import json

    camera, = json.loads((work/"camera.json").read_text())["cameras"]
    w, h = camera["width"], camera["height"]
    distortion = camera.get("distortion", {})
    fish = camera["camera_model"] == "opencv_fisheye"
    names = ("k1", "k2", "k3", "k4") if fish else ("k1", "k2", "p1", "p2", "k3")
    d = np.array([distortion.get(k, 0.) for k in names])
    k = np.array([[camera["fx"], 0., camera["cx"]], [0., camera["fy"], camera["cy"]],
                  [0., 0., 1.]])
    with np.load(work/"model.npz") as model:
        keys, r, c, xyz, image, point, uv = (model[name] for name in
                                             ("keys", "R", "C", "xyz", "image", "point", "uv"))
    rays = xyz[point] - c[image]
    local = np.einsum("nij,nj->ni", r[image], rays)
    project = cv2.fisheye.projectPoints if fish else cv2.projectPoints
    xy = project(local[:, None], np.zeros(3), np.zeros(3), k, d)[0][:, 0]
    error = np.linalg.norm(xy-uv, axis=1)
    rays /= np.linalg.norm(rays, axis=1)[:, None]
    shared = np.flatnonzero((np.diff(point) == 0) & (np.diff(image) == 1))
    for i, (a, b) in enumerate(zip(keys, keys[1:])):
        rows = shared[image[shared] == i]
        if not len(rows):
            yield [a, b, 0, 0, 0, "", ""]
            continue
        cosine = np.sum(rays[rows]*rays[rows+1], axis=1)
        angle = np.degrees(np.arccos(np.clip(cosine, -1, 1)))
        cells = np.floor(uv[rows]*[4/w, 4/h]).clip(0, 3)
        both = np.r_[rows, rows+1]
        yield [a, b, len(rows), len(np.unique(cells, axis=0)), (local[both, 2] > 0).sum(),
               np.median(angle), np.sqrt(np.mean(error[both]**2))]


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("work", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    with args.output.open("w", newline="") as stream:
        writer = csv.writer(stream, lineterminator="\n")
        writer.writerow(["first", "second", "shared", "cells_4x4_first", "positive_observations",
                         "median_angle_deg", "rmse_px"])
        writer.writerows(edges(args.work))
