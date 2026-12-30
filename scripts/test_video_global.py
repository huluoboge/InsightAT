import subprocess
import sys
import unittest
from pathlib import Path

try:
    import cv2
    import numpy as np
except ImportError:
    raise SystemExit(77)

from video_global import (ba, compact, residual, similarity_align, triangulate,
                          validate_support)
from video_flow import Camera
from video_readout import Readout, estimate_readout, _projector


class GlobalTest(unittest.TestCase):
    def test_row_motion(self):
        cam = Camera(dict(cameras=[dict(width=640, height=480, fx=500, fy=500, cx=320,
                                       cy=240, camera_model="brown")]))
        times = np.array([0., .05, .1, .15, .2])
        keys = [0, 2, 4]
        t = times[keys]-.1
        r = np.repeat(np.eye(3)[None], 3, axis=0)
        c = np.column_stack((t, 0*t, 0*t))
        xyz = np.array([[0., -1., 4.], [0., 0., 4.], [0., 1., 4.]])
        middle = np.array([[320., 115.], [320., 240.], [320., 365.]])
        for seconds in (.02, -.02, 0.):
            motion = Readout(cam, seconds, times, keys, r, c)
            raw = middle.copy()
            raw[:, 0] -= 500*seconds*(raw[:, 1]/480-.5)/4
            fixed = motion.landmarks(raw, xyz, np.ones(3, int), np.arange(3))
            np.testing.assert_allclose(fixed, middle, atol=1e-5)
            np.testing.assert_allclose(motion.frame(2, xyz, raw), fixed)
        with self.assertRaises(ValueError):
            Readout(cam, .02, [0.]*5, keys, r, c)

    def test_localized_readout(self):
        cam = Camera(dict(cameras=[dict(width=640, height=480, fx=500, fy=500, cx=320,
                                       cy=240, camera_model="brown")]))
        t = np.arange(5)*.05
        poses = [dict(status="solved", R=np.eye(3).ravel(), C=[s*s, 0., 0.]) for s in t]
        poses[1] = dict(status="too_few_tracks")
        keys = [0, 2, 4]
        image = np.array([0, 2, 1, 2])
        motion, rows = Readout.from_localized(cam, .02, t, poses, keys, image)
        np.testing.assert_array_equal(rows, [0, 3, 1, 3])
        np.testing.assert_allclose(motion.centers[rows, 0], t[np.array(keys)[image]]**2)
        np.testing.assert_allclose(motion.velocity[:, 0], [.1, .15, .3, .35])
        poses[2] = dict(status="pnp_rejected")
        with self.assertRaisesRegex(ValueError, "Missing keyframe"):
            Readout.from_localized(cam, .02, t, poses, keys, image)

    def test_readout_projection(self):
        # Compare grouped elimination with an explicit weighted least-squares
        # solve, including missing indices and a rank-deficient landmark.
        rng = np.random.default_rng(15)
        ids = np.array([7, 2, 4, 7, 2, 7, 4])
        jac = rng.normal(size=(len(ids), 2, 3))
        jac[ids == 4, :, 2] = 0.
        weights = rng.uniform(.1, 1., len(ids))
        values = rng.normal(size=(len(ids), 2, 2))
        projected = _projector(jac, ids, weights)(values)
        for i in np.unique(ids):
            group = ids == i
            a = (jac[group]*weights[group, None, None]).reshape(-1, 3)
            b = values[group].reshape(-1, 2)
            expected = b-a @ np.linalg.lstsq(a, b, rcond=None)[0]
            np.testing.assert_allclose(projected[group].reshape(-1, 2), expected, atol=1e-10)

    def test_estimate_readout(self):
        cam = Camera(dict(cameras=[dict(width=640, height=480, fx=500, fy=500, cx=320,
                                       cy=240, camera_model="brown")]))
        t = np.arange(10)*.04
        ids = np.arange(len(t))
        c = np.column_stack((np.sin(t*12)*.15, t*.4, np.cos(t*15)*.1))
        r = np.repeat(np.eye(3)[None], len(t), axis=0)
        xyz = np.random.default_rng(21).uniform([-1., -1., 3.], [1., 1., 5.], (200, 3))
        image = np.tile(ids, len(xyz))
        point = np.repeat(np.arange(len(xyz)), len(ids))
        local = xyz[point]-c[image]
        ideal = cv2.projectPoints(local, np.zeros(3), np.zeros(3), cam.k, cam.d)[0][:, 0]
        for sign in (1, -1):
            motion = Readout(cam, sign*.012, t, ids, r, c)
            for truth, status in [(.023, "accepted"), (.012, "weak_update"),
                                  (.06, "outside_frame"),
                                  (-.012, "outside_frame")]:
                raw = ideal.copy()
                for _ in range(6):
                    dt = sign*truth*(raw[:, 1]/480-.5)
                    x = local-dt[:, None]*motion.velocity[image]
                    raw = cv2.projectPoints(x, np.zeros(3), np.zeros(3), cam.k, cam.d)[0][:, 0]
                seconds, report = estimate_readout(motion, image, r, c, xyz, image, point, raw)
                self.assertEqual(report["status"], status)
                expected = sign*truth if status == "accepted" else motion.seconds
                self.assertAlmostEqual(seconds, expected, delta=.0003)
        still = Readout(cam, .012, t, ids, r, np.zeros_like(c))
        _, report = estimate_readout(still, image, r, np.zeros_like(c), xyz, image, point, ideal)
        self.assertEqual(report["status"], "unobservable")

    def test_row_rotation(self):
        cam = Camera(dict(cameras=[dict(width=640, height=480, fx=500, fy=500, cx=320,
                                       cy=240, camera_model="brown")]))
        t = np.array([-.1, 0., .1])
        r = np.array([cv2.Rodrigues(np.array([0., a, 0.]))[0] for a in t])
        motion = Readout(cam, .02, t, [0, 1, 2], r, np.zeros((3, 3)))
        raw = np.array([[320.+500*np.tan(.005), 360.]])
        fixed = motion.frame(1, [[0., .24, 1.]], raw)
        np.testing.assert_allclose(fixed, [[320., 360.]], atol=.01)

    def test_geometry(self):
        cam = Camera(dict(cameras=[dict(width=640, height=480, fx=510, fy=520, cx=320,
                                       cy=240, camera_model="brown",
                                       distortion=dict(k1=.04, p1=-.006, p2=.01))]))
        rng = np.random.default_rng(9)
        xyz = rng.uniform([-1, -.8, 3], [1, .8, 6], size=(80, 3))
        r = np.array([cv2.Rodrigues(np.array([0., a, 0.]))[0] for a in (0., .06, .13)])
        c = np.array([[0., 0., 0.], [.35, .12, 0], [.75, 0., .05]])
        image = np.tile(np.arange(3), len(xyz))
        point = np.repeat(np.arange(len(xyz)), 3)
        uv = np.stack([cv2.projectPoints(xyz, rot, -rot@cen, cam.k, cam.d)[0][:, 0]
                       for rot, cen in zip(r, c)], axis=1).reshape(-1, 2)
        self._check_scene(cam, r, c, xyz, image, point, uv)

    def test_fisheye_geometry(self):
        cam = Camera(dict(cameras=[dict(width=512, height=512, fx=190, fy=191, cx=255,
                                       cy=256, camera_model="opencv_fisheye",
                                       distortion=dict(k1=.003, k2=.001, k3=-.002, k4=.0002))]))
        rng = np.random.default_rng(4)
        xyz = rng.uniform([-0.6, -.5, 2.5], [0.6, .5, 4.5], size=(60, 3))
        r = np.array([cv2.Rodrigues(np.array([0., a, 0.]))[0] for a in (0., .05, .11)])
        c = np.array([[0., 0., 0.], [.28, .08, 0], [.55, 0., .04]])
        image = np.tile(np.arange(3), len(xyz))
        point = np.repeat(np.arange(len(xyz)), 3)
        uv = np.stack([cv2.fisheye.projectPoints(
            xyz[:, None], cv2.Rodrigues(rot)[0], -rot@cen, cam.k, cam.d)[0][:, 0]
                       for rot, cen in zip(r, c)], axis=1).reshape(-1, 2)
        self._check_scene(cam, r, c, xyz, image, point, uv)

    def _check_scene(self, cam, r, c, xyz, image, point, uv):
        initial, strength = triangulate(cam, r, c, image, point, uv)
        np.testing.assert_allclose(initial, xyz, atol=1e-5)
        self.assertGreater(strength.min(), .00012)
        perturbed = c.copy()
        perturbed[1, 2] += .04
        rot, cen, pts = ba(binary, cam, r, perturbed, initial, image, point, uv, 2)
        np.testing.assert_allclose(cen, c, atol=1e-4)
        np.testing.assert_allclose(rot[0], r[0], atol=1e-10)
        self.assertLess(residual(cam, rot, cen, pts, image, point, uv).max(), .001)

    def test_reject_disconnected(self):
        with self.assertRaisesRegex(ValueError, "Disconnected"):
            validate_support(4, np.tile([0, 1, 2, 3], 6), np.repeat(np.arange(12), 2))
        with self.assertRaisesRegex(ValueError, "Disconnected"):
            validate_support(4, np.r_[np.tile([0, 1, 2, 3], 6), 1, 2],
                             np.repeat(np.arange(13), 2))
        with self.assertRaisesRegex(ValueError, "Repeated"):
            validate_support(2, np.tile([0, 0, 1], 6), np.repeat(np.arange(6), 3))

    def test_drop_singleton(self):
        image, point, _, xyz = compact(np.array([True, False, True, True]),
                                       np.array([0, 1, 0, 1]), np.array([0, 0, 1, 1]),
                                       np.zeros((4, 2)), np.eye(2, 3))
        np.testing.assert_array_equal(image, [0, 1])
        np.testing.assert_array_equal(point, [0, 0])
        np.testing.assert_array_equal(xyz, [[0, 1, 0]])

    def test_similarity_align(self):
        src = np.array([[0., 0., 0.], [1., 0., 0.], [0., 2., 0.], [0., 0., 3.]])
        rotation = cv2.Rodrigues(np.array([0.2, -0.1, 0.3]))[0]
        dst = 1.7 * (src @ rotation) + np.array([0.4, -0.2, 0.8])
        fitted, scale, translation, error = similarity_align(src, dst)
        np.testing.assert_allclose(scale, 1.7, atol=1e-9)
        np.testing.assert_allclose(src @ fitted * scale + translation, dst, atol=1e-9)
        self.assertLess(error, 1e-9)

    def test_invalid_baseline(self):
        result = subprocess.run([binary], input=b"2 10 20 0 4\n")
        self.assertEqual(result.returncode, 1)


if __name__ == "__main__":
    binary = Path(sys.argv.pop(1)) if len(sys.argv) > 1 else Path("build/isat_video_ba")
    unittest.main()
