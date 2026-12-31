"""Convert a TUM-VI or EuRoC stereo sequence to Rig inputs with the IMU as body origin."""
import argparse
import csv
import json
from pathlib import Path

import cv2
import numpy as np
import yaml


def convert(scene, output, limit):
    chain_path = scene / "dso/camchain.yaml"
    euroc = not chain_path.exists()
    chain = yaml.safe_load(chain_path.read_text()) if not euroc else {}
    cameras, slots = [], []
    for name in ("cam0", "cam1"):
        if euroc:
            cam = yaml.safe_load((scene / "mav0" / name / "sensor.yaml").read_text())
            cam["T_cam_imu"] = np.linalg.inv(np.array(cam["T_BS"]["data"]).reshape(4, 4))
            cam["distortion_coeffs"] = cam["distortion_coefficients"] + [0.]
        else:
            cam = chain[name]
        if cam["distortion_model"] != ("radial-tangential" if euroc else "equidistant"):
            raise ValueError("unexpected distortion model")
        width, height = cam["resolution"]
        fx, fy, cx, cy = cam["intrinsics"]
        cameras.append(dict(id=name, camera_model="brown" if euroc else "opencv_fisheye", width=width, height=height,
                            fx=fx, fy=fy, cx=cx, cy=cy, intrinsics_mode="fixed",
                            distortion=dict(zip(("k1", "k2", "p1", "p2", "k3") if euroc else ("k1", "k2", "k3", "k4"), cam["distortion_coeffs"]))))
        transform = np.asarray(cam["T_cam_imu"])
        r, t = transform[:3, :3], transform[:3, 3]
        vector = cv2.Rodrigues(r)[0].ravel()
        half = np.linalg.norm(vector) / 2
        q = np.r_[vector * .5 * np.sinc(half/np.pi), np.cos(half)]
        slots.append(dict(id=name, camera_id=name, q_body_to_sensor_xyzw=q.tolist(),
                          center_in_body_m=(-r.T @ t).tolist()))
    rig = dict(id="euroc" if euroc else "tumvi", body_frame="imu0", reference_slot="cam0", slots=slots,
               imus=[dict(id="imu0", q_body_to_sensor_xyzw=[0, 0, 0, 1], center_in_body_m=[0, 0, 0])])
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
