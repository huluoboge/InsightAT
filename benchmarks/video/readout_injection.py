"""Inject signed line delays into archived fisheye observations, without re-running SfM."""
import argparse
import json
from pathlib import Path
import sys
import time

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2]/"scripts"))
from video_flow import Camera
from video_readout import Readout, estimate_readout


def inject(cam, local, measured, omega, velocity, seconds):
    """Forward-render each row by finite rotation and translation, retaining pixel noise."""
    if not seconds:
        return measured.copy()
    speed = np.linalg.norm(omega, axis=1, keepdims=True)
    axis = omega / np.maximum(speed, 1e-12)
    noise = measured-cam.project_local(local)[0]
    raw = measured.copy()
    for _ in range(10):
        dt = seconds*(raw[:, 1:2]/cam.size[0]-.5)
        x = local-dt*velocity
        angle = speed*dt
        y = x*np.cos(angle)+np.cross(axis, x)*np.sin(angle)
        y += axis*np.sum(axis*x, axis=1, keepdims=True)*(1-np.cos(angle))
        nxt = cam.project_local(y)[0]+noise
        changed = np.abs(nxt[:, 1]-raw[:, 1])
        raw = nxt
    raw[(y[:, 2] <= 0) | (changed > 1e-4)] = np.nan
    return raw


def run(work):
    cam = Camera(work/"camera.json")
    frames = json.loads((work/"video/poses.json").read_text())["frames"]
    with np.load(work/"model.npz") as model:
        keys, r, c, xyz, image, point, uv = (model[k] for k in
                                             ("keys", "R", "C", "xyz", "image", "point", "uv"))
    t = [f["timestamp"] for f in frames]
    motion, views = Readout.from_localized(cam, .01, t, frames, keys, image)
    local = np.einsum("nij,nj->ni", r[image], xyz[point]-c[image])
    report = dict(frames=len(frames), keys=len(keys), observations=len(uv), cases=[])
    for ms in (0, 20, -20):
        start = time.perf_counter()
        raw = inject(cam, local, uv, motion.omega[views], motion.velocity[views], ms/1000)
        keep = np.isfinite(raw).all(axis=1) & (raw >= 0).all(axis=1) & (raw < cam.size[::-1]).all(axis=1)
        obs, v, p = raw[keep], views[keep], point[keep]
        motion.seconds = -.01 if ms < 0 else .01
        trial, info = estimate_readout(motion, v, r, c, xyz, image[keep], p, obs)
        motion.seconds = trial
        fixed = motion.landmarks(obs, xyz, v, p)
        valid = np.isfinite(fixed).all(axis=1)

        def error(x):
            norm = np.linalg.norm(x[valid]-uv[keep][valid], axis=1)
            return dict(rmse_px=float(np.mean(norm**2)**.5), p95_px=float(np.percentile(norm, 95)))

        report["cases"].append(dict(injected_ms=ms, estimate=info, applied_ms=motion.seconds*1000,
                                    visible=len(obs), valid=int(valid.sum()), before=error(obs),
                                    after=error(fixed), elapsed_s=time.perf_counter()-start))
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("work", type=Path)
    print(json.dumps(run(parser.parse_args().work), indent=2, allow_nan=False))
