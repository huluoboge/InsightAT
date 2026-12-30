import unittest

try:
    import cv2
    import numpy as np
except ImportError:
    raise SystemExit(77)

from video_submaps import fuse, gaps, graph, jump, repair_regions, windows
from video_sim3 import Sim3, fit


class SubmapTest(unittest.TestCase):
    def setUp(self):
        self.frames = [dict(frame=i, timestamp=i*.05, path=str(i)) for i in range(100)]
        self.track = {i: dict(R=np.eye(3).ravel(), C=[i*.1, 0, 0]) for i in range(100)}
        self.t = Sim3(2.5, cv2.Rodrigues(np.array([.2, -.4, .7]))[0], np.array([3., 2., 1.]))

    def transformed(self, start, stop):
        inv = self.t.inverse()
        return {k: dict(C=inv.apply(np.array(self.track[k]["C"])),
                        R=self.t.rotation.ravel()) for k in range(start, stop)}

    def test_straight_overlap_with_outliers(self):
        other = self.transformed(0, 100)
        for k in range(15):
            other[k]["C"] = [99, -300, 4]
        transform, _, _, inliers, _ = fit(self.track, other)
        self.assertEqual(inliers, 85)
        self.assertAlmostEqual(transform.scale, self.t.scale)
        np.testing.assert_allclose(transform.rotation, self.t.rotation, atol=1e-8)
        np.testing.assert_allclose(transform.shift, self.t.shift, atol=1e-8)

    def test_loop_fusion(self):
        tracks = [dict(list(self.track.items())[:70]), self.transformed(35, 100)]
        maps, edges, _ = graph(tracks, self.track)
        self.assertEqual(len(edges), 3)
        for i, row in enumerate(fuse(self.frames, tracks, maps)):
            np.testing.assert_allclose(row["C"], self.track[i]["C"], atol=1e-7)
            np.testing.assert_allclose(row["R"], self.track[i]["R"], atol=1e-7)

    def test_seam_cannot_establish_scale(self):
        tracks = [dict(list(self.track.items())[:51]), self.transformed(50, 100)]
        with self.assertRaisesRegex(ValueError, "Disconnected"):
            graph(tracks, None)
        maps, _, seams = graph(tracks, self.track)
        self.assertEqual(len(seams), 1)
        np.testing.assert_allclose(maps[1].apply(tracks[1][50]["C"]), [5., 0, 0], atol=1e-6)
        self.assertEqual(repair_regions([(1, 4), (8, 12), (40, 43)], 15),
                         [(1, 12), (40, 43)])

    def test_discontinuity_accounts_for_elapsed_time(self):
        self.assertIsNone(jump(self.frames, self.track))
        for k in range(40, 100):
            self.track[k]["C"][0] += 10
        self.assertEqual(jump(self.frames, self.track), 40)
        for frame in self.frames[40:]:
            frame["timestamp"] += 5.
        self.assertIsNone(jump(self.frames, self.track))

    def test_nonzero_cycle_residual(self):
        noisy = self.transformed(20, 100)
        for k, pose in noisy.items():
            pose["C"] += np.array([0., 0., .01*np.sin(k)])
        maps, _, _ = graph([dict(list(self.track.items())[:60]), noisy], self.track)
        self.assertAlmostEqual(maps[1].scale, self.t.scale, delta=.02)
        self.assertAlmostEqual(np.linalg.det(maps[1].rotation), 1., places=6)

    def test_missing_and_degenerate(self):
        tracks = [self.transformed(0, 20), self.transformed(50, 95)]
        self.assertEqual(gaps(self.frames, tracks), [(20, 50), (95, 100)])
        with self.assertRaisesRegex(ValueError, "Disconnected"):
            graph(tracks, None)
        self.assertIsNone(fit(self.track, dict.fromkeys(self.track, self.track[0])))
        self.assertEqual(list(windows(100, 50, 20)), [(0, 50), (30, 80), (60, 100)])
        with self.assertRaises(ValueError):
            list(windows(100, 20, 20))


if __name__ == "__main__":
    unittest.main()
