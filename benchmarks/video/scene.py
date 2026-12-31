"""Render deterministic calibrated frames for the video pipeline smoke test."""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np


def render(root, model):
    directory = root / model
    images = directory / "images"
    images.mkdir(parents=True, exist_ok=True)
    fish = model == "opencv_fisheye"
    focal = 340 if fish else 520
    camera = dict(camera_model=model, width=800, height=600, fx=focal, fy=focal,
                  cx=400, cy=300, intrinsics_mode="fixed")
    camera["distortion"] = dict.fromkeys(
        ("k1", "k2", "k3", "k4") if fish else ("k1", "k2", "k3", "p1", "p2"), 0.)
    if fish:
        camera["theta_max"] = 1.48
    (directory / "camera.json").write_text(json.dumps(dict(schema_version=1, cameras=[camera])))
    y, x = np.mgrid[-300:300, -400:400].astype(np.float32) / focal
    if fish:
        radius = np.maximum(np.hypot(x, y), 1e-7)
        scale = np.tan(radius) / radius
        x, y = x * scale, y * scale
    rng = np.random.default_rng(42)
    textures = []
    for _ in range(3):
        noise = rng.integers(0, 256, (600, 800), dtype=np.uint8)
        textures.append(cv2.resize(noise, (2400, 1800), interpolation=cv2.INTER_CUBIC))
    frames = []
    for i in range(18):
        angle = i * .32
        center = [1.3 * np.sin(angle), .45 * np.cos(angle), .15 * np.sin(2 * angle)]
        for layer, depth in enumerate((6., 4.5, 3.5)):
            u = center[0] + x * (depth - center[2])
            v = center[1] + y * (depth - center[2])
            plane = cv2.remap(textures[layer], (1200 + u * 100).astype("f"),
                              (900 + v * 100).astype("f"), cv2.INTER_LINEAR,
                              borderMode=cv2.BORDER_REFLECT)
            if layer == 0:
                image = plane
            else:
                mask = (v > .7) if layer == 1 else ((v < -.4) & (abs(u) < 2))
                image[mask] = plane[mask]
        name = f"view-{18-i:02d}.png"
        assert cv2.imwrite(str(images / name), image)
        frames.append(dict(frame=i, timestamp=i / 15, path=name, center=center))
    (images / "frames.json").write_text(json.dumps(dict(schema_version=1, frames=frames)))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    args = parser.parse_args()
    for name in ("brown", "opencv_fisheye"):
        render(args.root, name)
