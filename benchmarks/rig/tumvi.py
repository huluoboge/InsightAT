"""Convert a TUM-VI stereo sequence to Rig inputs with the IMU as body origin."""
import argparse
import csv
import json
from pathlib import Path

import cv2
import numpy as np
import yaml


def convert(scene, output, limit):
    chain = yaml.safe_load((scene / "dso/camchain.yaml").read_text())
    cameras, slots = [], []
    for name in ("cam0", "cam1"):
        cam = chain[name]
        if cam["distortion_model"] != "equidistant":
            raise ValueError("expected equidistant calibration")
        width, height = cam["resolution"]
        fx, fy, cx, cy = cam["intrinsics"]
        cameras.append(dict(id=name, camera_model="opencv_fisheye", width=width, height=height,
                            fx=fx, fy=fy, cx=cx, cy=cy, intrinsics_mode="fixed",
                            distortion=dict(zip(("k1", "k2", "k3", "k4"), cam["distortion_coeffs"]))))
        transform = np.asarray(cam["T_cam_imu"])
        r, t = transform[:3, :3], transform[:3, 3]
        vector = cv2.Rodrigues(r)[0].ravel()
        half = np.linalg.norm(vector) / 2
        q = np.r_[vector * .5 * np.sinc(half/np.pi), np.cos(half)]
        slots.append(dict(id=name, camera_id=name, q_body_to_sensor_xyzw=q.tolist(),
                          center_in_body_m=(-r.T @ t).tolist()))
    rig = dict(id="tumvi", body_frame="imu0", reference_slot="cam0", slots=slots)
    output.mkdir(parents=True, exist_ok=True)
    (output / "rigs.json").write_text(json.dumps(dict(schema_version=1, cameras=cameras,
                                                      rigs=[rig]), indent=2))
    with (output / "captures.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow("session_id rig_id group_id slot_id timestamp_ns path".split())
        for slot in slots:
            path = scene.resolve() / "mav0" / slot["id"]
            with (path / "data.csv").open(newline="") as source:
                rows = csv.reader(source)
                next(rows)
                for i, (timestamp, name) in enumerate(rows):
                    if limit and i >= limit:
                        break
                    writer.writerow([scene.name, rig["id"], timestamp, slot["id"], timestamp,
                                     path / "data" / name])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scene", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--limit", type=int, default=0)
    options = parser.parse_args()
    convert(options.scene, options.output, options.limit)
