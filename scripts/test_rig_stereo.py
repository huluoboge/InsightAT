"""Fixed stereo BA regression with rotated mounts and unequal focal lengths."""
import sys
from pathlib import Path

try:
    import cv2
    import numpy as np
except ImportError:
    sys.exit(77)

from rig_stereo import Camera, flow, refine

rng = np.random.default_rng(42)
points = rng.uniform([-1, -.8, 2], [1, .8, 4], (80, 3))
poses = np.array([[0., 0, 0, 0, 0, 0], [.01, .02, 0, -.2, .01, 0],
                  [.02, .04, .01, -.4, .02, .01]])
mounts = [(np.eye(3), np.zeros(3)),
          (cv2.Rodrigues(np.array([0., .03, -.01]))[0], np.array([-.12, .002, .004]))]
for model in ("brown", "opencv_fisheye"):
    cameras = [Camera({"cameras": [dict(camera_model=model, fx=310+i, fy=312, cx=256, cy=256,
                                        width=512, height=512,
                                        distortion=dict(k1=.01, k2=-.003, p1=.001, p2=-.002))]})
               for i in range(2)]
    observations = []
    for i, pose in enumerate(poses):
        local = points @ cv2.Rodrigues(pose[:3])[0].T + pose[3:]
        for j, (camera, (r, t)) in enumerate(zip(cameras, mounts)):
            pixels = camera.project_local(local @ r.T + t)[0]
            observations.extend((i, j, k, *p) for k, p in enumerate(pixels))
    initial = poses.copy()
    initial[1:, 3:] += .01
    result, xyz, _ = refine(Path(sys.argv[1]), cameras, mounts, initial,
                            points + rng.normal(0, .005, points.shape), np.array(observations))
    np.testing.assert_allclose(result, poses, atol=1e-5)
    np.testing.assert_allclose(xyz, points, atol=1e-4)

# A projected initial guess permits patch registration beyond unseeded LK range.
cv2.setNumThreads(2)
source = rng.integers(0, 256, size=(320, 640), dtype=np.uint8)
target = np.roll(source, 128, axis=1)
pixels = rng.uniform([80, 80], [400, 240], (100, 2)).round().astype(np.float32)
expected = pixels + np.array([128, 0], np.float32)
dest, valid = flow(source, target, pixels, expected + .2)
assert valid.sum() > 90
np.testing.assert_allclose(dest[valid], expected[valid], atol=.1)
