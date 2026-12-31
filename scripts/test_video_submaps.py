import unittest
import tempfile
import sys
from pathlib import Path

try:
    import cv2
    import numpy as np
except ImportError:
    raise SystemExit(77)

from video_submaps import fuse, gaps, graph, jump, repair_regions, windows
from video_sim3 import Sim3, fit
from video_submaps import checked_merge, load, DisconnectedGraph, needs_retry, preserve_previous
from video_quality import alternate_paths, overlap_drift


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

    def test_false_closure_falls_back_to_temporal_solution(self):
        tracks = [{k: self.track[k] for k in range(a, a+40)} for a in (0, 20, 40, 60)]
        for scale, offset in [(1., 20.), (4., 0.)]:
            loop = {k: dict(C=np.array(self.track[k]["C"])*scale+[offset, 0, 0],
                            R=np.eye(3).ravel()) for k in range(75, 100)}
            loop.update({k: self.track[k] for k in range(25)})
            quality = {}
            maps, _, _ = graph(tracks, loop, quality)
            self.assertEqual(quality["loop"]["reason"], "cycle_conflict")
            self.assertEqual(len(maps), len(tracks))
            for k, p in enumerate(fuse(self.frames, tracks, maps)):
                np.testing.assert_allclose(p["C"], self.track[k]["C"], atol=1e-7)

    def test_cut_saves_local_gauges_without_overwriting_global(self):
        tracks = [self.transformed(0, 40), self.transformed(60, 100)]
        with tempfile.TemporaryDirectory() as tmp:
            video = Path(tmp)
            (video / "poses.json").write_text("previous")
            with self.assertRaises(DisconnectedGraph):
                checked_merge(video, self.frames, tracks, self.track, {})
            self.assertEqual((video / "poses.json").read_text(), "previous")
            self.assertEqual(load(video / "quality.json")["status"], "disconnected")
            groups = load(video / "components.json")["components"]
            self.assertEqual([g["gauge"] for g in groups], [0, 1])
            self.assertEqual([len(g["frames"]) for g in groups], [40, 40])

    def test_degenerate_overlap_and_drift(self):
        for step in (0., 1.e-10):
            left = dict(self.track)
            for k in range(30):
                left[k] = dict(C=[k*step, 0, 0], R=cv2.Rodrigues(
                    np.array([0., k*.01, 0.]))[0].ravel())
            self.assertIsNone(fit(left, {k: left[k] for k in range(30)}))
        warped = self.transformed(0, 100)
        for k in range(50, 100):
            warped[k]["C"] *= 2
        self.assertAlmostEqual(overlap_drift(self.track, warped, list(self.track)), -np.log(2))

    def test_bridges_and_stop(self):
        edges = [(0, 1), (1, 2), (0, 2), (0, 3), (3, 2), (3, 4)]
        self.assertEqual(alternate_paths(5, edges, 0, 2), 2)
        self.assertEqual(alternate_paths(5, edges, 3, 4), 0)
        for k in range(60, 100):
            self.track[k]["C"] = self.track[59]["C"]
        self.assertIsNone(jump(self.frames, self.track))

    def test_retry_is_scoped_to_current_map(self):
        result = dict(status="completed", run_id="current")
        self.assertTrue(needs_retry(result, dict(status="rejected", run_id="current")))
        self.assertFalse(needs_retry(result, dict(status="rejected", run_id="stale")))
        self.assertFalse(needs_retry(dict(status="failed", failed_step="match"), {}))

    def test_relative_pose_error_with_global_scale_and_missing_frames(self):
        sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"benchmarks/video"))
        try:
            from trajectory import relative_error
        finally:
            sys.path.pop(0)
        ref = {k: (np.array(p["C"]), np.eye(3)) for k, p in self.track.items()}
        est = self.transformed(0, 100)
        del est[40]
        stats = relative_error(ref, est, [f["timestamp"] for f in self.frames], 2.5, 1)
        self.assertEqual((stats["available"], stats["count"]), (80, 78))
        self.assertAlmostEqual(stats["rmse_mm"], 0.)
        self.assertLess(stats["rmse_deg"], 1.e-5)

    def test_rollback_preserves_published_map(self):
        with tempfile.TemporaryDirectory() as tmp:
            work = Path(tmp)
            video = work / "video"
            video.mkdir()
            for name in ("poses.json", "summary.json"):
                (video / name).write_text("original")
            (work / "sparse.ply").write_bytes(b"original")
            quality = dict(loop=dict(decision="rollback"))
            preserve_previous(work, quality, dict(status="supported"))
            self.assertEqual(quality["status"], "low_confidence")
            backup = work / quality["previous"]
            (video / "poses.json").write_text("new")
            self.assertEqual((backup / "poses.json").read_text(), "original")
            self.assertEqual((backup / "sparse.ply").read_bytes(), b"original")
            self.assertEqual(load(backup / "quality.json")["status"], "supported")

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
