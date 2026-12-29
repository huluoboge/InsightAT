import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

try:
    import cv2
    import numpy as np
except ImportError:
    raise SystemExit(77)

from video_flow import Camera, compact, motion, select, timeline
from video_poses import anchor_intervals, interpolate, merge, solve, suggested_ranges, validate_map


class VideoFlowTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.path = Path(self.temp.name)
        self.rng = np.random.default_rng(0)
        self.xyz = self.rng.uniform([-1, -.8, 2], [1, .8, 5], (150, 3))

    def camera(self, fish):
        config = dict(width=320, height=240, fx=190., fy=190., cx=160., cy=120.,
                      camera_model="opencv_fisheye" if fish else "brown",
                      distortion=dict(k1=.04, k2=-.005))
        path = self.path / "camera.json"
        path.write_text(json.dumps(dict(cameras=[config])))
        return Camera(path)

    def test_geometric_motion_and_pnp(self):
        for fish in (True, False):
            cam = self.camera(fish)
            project = cv2.fisheye.projectPoints if fish else cv2.projectPoints
            r = np.array([.03, .08, .02])
            zero = np.zeros(3)
            t = np.array([.4, .03, .01])

            def pixels(rvec, translation):
                return project(self.xyz[:, None], rvec, translation, cam.k, cam.d)[0][:, 0]

            a = cam.rays(pixels(zero, zero))
            residual, angle = motion(a, cam.rays(pixels(r, zero)))
            self.assertLess(residual, .001)
            self.assertAlmostEqual(angle, np.degrees(np.linalg.norm(r)), places=3)
            self.assertGreater(motion(a, cam.rays(pixels(zero, t)))[0], 1.)
            obs = pixels(r, t)
            obs[:30] += 18
            result = solve(cam, self.xyz, obs, None)
            self.assertEqual(result["inliers"], 120)
            self.assertLess(result["rmse_px"], .001)
            self.assertEqual(solve(cam, self.xyz[:29], obs[:29], None)["status"], "too_few_tracks")

    def test_scale_collapse(self):
        def check(steps):
            x = np.cumsum([0, *steps])
            validate_map([dict(image_index=i, C=[x[i], 0, 0]) for i in reversed(range(len(x)))])

        for scale in (.00001, 1., 1000.):
            normal = [scale]*20
            pan = [scale*.0001]*8
            jump = [scale*40]
            check(normal + pan)
            check(normal + jump)
            with self.assertRaisesRegex(ValueError, "scale collapse"):
                check(normal + pan + jump + normal)
            with self.assertRaisesRegex(ValueError, "scale collapse"):
                check(normal + jump + pan + normal)

    def test_depth_break_across_unregistered_keyframe(self):
        frames = [dict(keyframe=True, image_index=i, path=str(i)) for i in range(8)]
        poses = [dict(image_index=i, C=[0, 0, 0]) for i in (0, 2, 5, 7)]
        obs = {str(i): (range(10) if i < 3 else range(10, 20), None) for i in range(8)}
        points = [[0, 0, 1]]*10 + [[0, 0, 100]]*10
        with patch("video_poses.observations", return_value=(obs, points)):
            self.assertEqual(suggested_ranges(self.path, frames, poses, None), [(0, 3), (3, 8)])

    def test_unregistered_gap(self):
        frames = [dict(keyframe=i % 2 == 0) for i in range(31)]
        spans = list(anchor_intervals(frames, {0, 30}))
        self.assertEqual(spans, [(-1, 0), (0, 6), (24, 30), (30, 31)])
        self.assertEqual(list(anchor_intervals(frames[:7], {0, 6})),
                         [(-1, 0), (0, 6), (6, 7)])

    def test_static(self):
        for value in (3, 128):
            for i in range(20):
                image = np.full((240, 320), value, np.uint8)
                cv2.imwrite(str(self.path / f"{i:03d}.png"), image)
            rows = timeline(self.path, "s")
            with self.assertRaisesRegex(ValueError, "No usable motion"):
                select(self.path, rows, self.camera(True), 1.25)
            self.assertEqual(sum(f["keyframe"] for f in rows), 1)

    def test_keyframe_budget(self):
        frames = [dict(keyframe=True, reason="parallax", residual_deg=1.5, turn_deg=2.)
                  for _ in range(100)]
        frames[3]["reason"] = "tracking_loss"
        compact(frames, 20)
        self.assertTrue(all(frames[i]["keyframe"] for i in (0, 3, 99)))
        self.assertLess(sum(f["keyframe"] for f in frames), 25)

    def test_prior_and_bidirectional_consistency(self):
        a = dict(R=np.eye(3).ravel(), C=[0, 0, 0])
        b = dict(R=np.eye(3).ravel(), C=[4, 0, 0])
        _, t = interpolate(a, b, .25)
        np.testing.assert_allclose(t.ravel(), [-1, 0, 0])
        ids, _ = merge((np.array([1, 2]), np.array([[0, 0], [1, 1]])),
                       (np.array([1, 2]), np.array([[1, 0], [5, 5]])))
        self.assertEqual(ids.tolist(), [1])


if __name__ == "__main__":
    unittest.main()
