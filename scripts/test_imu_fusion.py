"""Synthetic metric recovery and input rejection for the native trajectory solver."""
import json
import sys
import tempfile
import unittest
from unittest.mock import patch
from pathlib import Path

try:
    import cv2
    import numpy as np
except ImportError:
    sys.exit(77)

from imu_fusion import integrate, solve
from imu_clock import clock_terms, estimate_offset
from imu_input import intervals_for, read_samples

BINARY = Path(sys.argv.pop(1))


class Fusion(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.work = Path(tmp.name)
        self.csv = self.work / "data.csv"
        self.cal = self.work / "rigs.json"
        self.cal.write_text((Path(__file__).parents[1]/"benchmarks/rig/rigs.json").read_text())

    def test_interpolation(self):
        origin = 1700000000000000001
        t = np.array([origin+5, origin+15])
        self.csv.write_text("".join(f"{origin+i},{i},0,0,0,0,0\n" for i in [0, 10, 20]))
        samples, = read_samples(self.csv, t, 1)
        np.testing.assert_allclose(samples[:, 1], [7, 12])
        for stamps in ([0, 10, 10, 20], [10, 20], [0, 20, 10], [0, 1, 2, 19, 20]):
            self.csv.write_text("".join(f"{origin+i},0,0,0,0,0,0\n" for i in stamps))
            with self.assertRaises(ValueError):
                read_samples(self.csv, t, 0)

    def test_gyro_derivative(self):
        samples = np.tile([.005, .4, -.1, .9, .3, -.6, 9.8], (20, 1))
        edge = integrate(samples, np.zeros(3), True)
        for axis in np.eye(3):
            delta = axis*1e-5
            shifted = integrate(samples, delta)
            for k in (1, 2):
                np.testing.assert_allclose((shifted[k]-edge[k])/1e-5, edge[k+4] @ axis, atol=2e-6)

    def test_clock(self):
        times = np.arange(100, dtype=np.int64)*50000000
        t = times*1e-9
        q = np.array([cv2.Rodrigues(np.array([0., 0., np.sin(5*x)]))[0] for x in t])
        ts = np.arange(-10, 1010, dtype=np.int64)*5000000
        samples = np.zeros((len(ts), 6))
        samples[:, 2] = 5*np.cos(5*ts*1e-9)+.05
        for shift in (-7800000, 4200000):
            fit = estimate_offset(times, q, ts-shift, samples)
            self.assertLess(abs(fit-shift), 50000)
        with self.assertRaises(ValueError):
            estimate_offset(times, q, ts, samples*0)

    def test_clock_terms(self):
        ts = np.arange(-5, 105)*1000000
        t = ts*1e-9
        samples = np.column_stack((t, np.sin(t), 2*t, t*t, 3*t, 9.81+t))
        times = np.array([0, 100000000])
        bias = np.array([.03, .01, -.01])

        def edge(delta):
            return integrate(intervals_for(ts+delta, samples, times)[0], bias)

        base = edge(0)
        derivative = clock_terms(times, ts, samples, bias, [base])[0]
        plus, minus = edge(100000), edge(-100000)
        skew = base[0].T @ (plus[0]-minus[0])
        dr = skew[[2, 0, 1], [1, 2, 0]]
        numerical = np.array([dr, plus[1]-minus[1], plus[2]-minus[2]])/.0002
        np.testing.assert_allclose(derivative, numerical, atol=3e-6)

    def test_information(self):
        from imu_model import stereo_information
        for fish in (True, False):
            cam = dict(k=[300., 300., 300., 300., 0., 0., 0., 0., 0.],
                       rotation=np.eye(3), center=[0., 0., 0.], fish=fish)
            cams = [cam, dict(cam, center=[.1, 0., 0.])]
            obs = np.array([[0., 0., i, 300., 300.] for i in range(4)] +
                           [[0., 1., i, u, v] for i, (u, v) in enumerate(
                              [(280, 300), (299.9, 300), (280, 305), (301, 300)])])
            right, weights, _ = stereo_information(cams, obs, 4)
            np.testing.assert_array_equal(right, np.arange(4, 8))
            self.assertGreater(weights[0], .99)
            self.assertLess(weights[1:].max(), .05)

    def test_joint_clock(self):
        self.motion(True)

    def test_motion(self):
        self.motion(False)

    def motion(self, varying):
        doc = json.loads(self.cal.read_text())
        rig = doc["rigs"][0]
        for sensor in rig["slots"]:
            sensor.update(readout_ms=0, offset_ms=0)
        cam = rig["slots"][0]
        cam.update(q_body_to_sensor_xyzw=[0, 1, 0, 0], center_in_body_m=[.15, 0, 0])
        self.cal.write_text(json.dumps(doc))
        frames, poses, lines = [], [], []
        for i in range(-2, 803):
            t = i*.005
            q = cv2.Rodrigues(np.array([.3*np.sin(5*t), 0., 0.] if varying
                                       else [0., 0., .6*t]))[0]
            a = q.T @ np.array([-4*np.sin(2*t), -np.cos(t), 9.81])
            gyro = f"{1.5*np.cos(5*t)},0,.01" if varying else "0,0,.61"
            lines.append(f"{i*5000000},{gyro},{a[0]},{a[1]},{a[2]}\n")
            if i % 10 or not 0 <= i <= 800:
                continue
            p = np.array([np.sin(2*t), np.cos(t), 0.])
            poses.append(dict(session_id="s", rig_id=rig["id"], group_id=f"k{i}",
                              R=q.T.ravel().tolist(), C=p.tolist()))
            frames.append(dict(status="solved", timestamp=t, frame=i//10,
                               R=(np.diag([-1, 1, -1]) @ q.T).ravel().tolist(),
                               C=((p+q @ cam["center_in_body_m"])/3).tolist()))
        self.csv.write_text("".join(lines))
        folder = self.work / "video"
        folder.mkdir()
        path = folder / "poses.json"
        path.write_text(json.dumps(dict(frames=frames)))
        fused = solve(self.work, self.csv, BINARY, self.cal)
        self.assertAlmostEqual(fused["summary"]["scale"], 3., places=2)
        self.assertAlmostEqual(fused["summary"]["gyro_bias_rad_s"][2], .01, places=4)
        np.testing.assert_allclose(fused["poses"][-1]["C"], np.array(frames[-1]["C"])*3, atol=.001)
        folder = self.work / "rig"
        folder.mkdir()
        (folder/"calibration.json").write_text(self.cal.read_text())
        (folder/"body_poses.json").write_text(json.dumps(dict(scale_status="metric", poses=poses)))
        (folder/"captures.csv").write_text("session_id,rig_id,group_id,timestamp_ns,status\n" +
            "".join(f"s,{rig['id']},k{i},{i*5000000},imported\n" for i in range(0, 801, 10)))
        result = solve(self.work, self.csv, BINARY)
        self.assertEqual(result["summary"]["scale"], 1.)
        np.testing.assert_allclose(result["poses"][-1]["C"], poses[-1]["C"], atol=.001)
        # The front camera looks down the negative world Z axis. Observe
        # the same landmarks with both mounts, perturb XYZ and one pixel.
        xyz = np.random.default_rng(42).uniform([-1., -1., -5.], [1., 1., -3.], (24, 3))
        pixels = []
        for i, pose in enumerate(poses):
            for j, mount in enumerate(rig["slots"]):
                r = np.diag([-1, 1, -1]) @ np.reshape(pose["R"], (3, 3))
                t = -r @ pose["C"]-np.diag([-1, 1, -1]) @ mount["center_in_body_m"]
                uv, _ = cv2.fisheye.projectPoints(xyz[:, None], cv2.Rodrigues(r)[0], t,
                    np.array([[320., 0, 512], [0, 320., 512], [0, 0, 1]]), np.zeros(4))
                pixels.extend((i, j, k, u, v) for k, (u, v) in enumerate(uv[:, 0]))
        obs = np.array(pixels)
        obs[0, 3] += 60
        left = obs[obs[:, 1] == 0]
        np.savez(self.work/"model.npz", keys=np.arange(len(frames)), xyz=(xyz+.01)/3,
                 image=left[:, 0].astype(int), point=left[:, 2].astype(int), uv=left[:, 3:])
        np.savez(folder/"model.npz", keys=[p["group_id"] for p in poses], xyz=xyz+.01,
                 observations=obs)
        if varying:
            # Deliberately leave a known residual after coarse synchronization.
            with patch("imu_fusion.estimate_offset", return_value=0):
                for cal, shift in [(self.cal, 1200000), (None, -1200000)]:
                    joint = solve(self.work, self.csv, BINARY, cal, tight=True,
                                  offset_ns=shift, joint_clock=True)
                    self.assertLess(abs(joint["summary"]["offset_ns"]), 100000)
                    self.assertFalse(joint["summary"]["clock_at_boundary"])
                # Even a deliberately wrong seed must not extrapolate IMU support.
                with self.assertRaisesRegex(ValueError, "insufficient IMU support"):
                    solve(self.work, self.csv, BINARY, tight=True, offset_ns=15000000,
                          joint_clock=True)
                limited = solve(self.work, self.csv, BINARY, tight=True, offset_ns=3500000,
                                joint_clock=True)
                self.assertTrue(limited["summary"]["clock_at_boundary"])
                self.assertEqual(limited["summary"]["ba_clock_ns"], -2000000)
            # Raw accelerometer over-reports by one percent. No change in gyro.
            scaled = []
            for line in lines:
                parts = line.split(",")
                scaled.append(",".join(parts[:4]+[str(float(x)*1.01) for x in parts[4:]]))
            self.csv.write_text("\n".join(scaled))
            for cal in (None, self.cal):
                joint = solve(self.work, self.csv, BINARY, cal, tight=True, joint_clock=True,
                              adaptive_stereo=cal is None, estimate_accel_gain=True)
                self.assertAlmostEqual(joint["summary"]["accel_gain"], 1/1.01, delta=.003)
            return
        for calibration in (self.cal, None):
            joint = solve(self.work, self.csv, BINARY, calibration, tight=True)
            self.assertLess(joint["summary"]["final_cost"], joint["summary"]["initial_cost"])
            self.assertEqual(len(joint["poses"]), len(frames))
            np.testing.assert_allclose(joint["xyz"], xyz, atol=.002)
            self.assertAlmostEqual(joint["poses"][-1]["gyro_bias_rad_s"][2], .01, places=4)
        with self.assertRaisesRegex(ValueError, "adaptive-stereo"):
            solve(self.work, self.csv, BINARY, self.cal, tight=True, adaptive_stereo=True)
        with self.assertRaisesRegex(ValueError, "adaptive-stereo"):
            solve(self.work, self.csv, BINARY, tight=True, adaptive_stereo=True,
                  max_stereo_range_m=4.)
        weak = solve(self.work, self.csv, BINARY, tight=True, estimate_accel_gain=True)
        self.assertFalse(weak["summary"]["gain_enabled"])
        # An ordinary file video only has tracks on keyframes.
        sparse = left[left[:, 0] % 4 == 0]
        np.savez(self.work/"model.npz", keys=np.arange(len(frames)), xyz=(xyz+.01)/3,
                 image=sparse[:, 0].astype(int), point=sparse[:, 2].astype(int), uv=sparse[:, 3:])
        partial = solve(self.work, self.csv, BINARY, self.cal, tight=True)
        self.assertEqual(partial["summary"]["localized_priors"], 60)
        self.assertAlmostEqual(partial["summary"]["scale"], 3., places=2)
        with self.assertRaises(ValueError):
            solve(self.work, self.csv, BINARY, self.cal, tight=True, refine_stereo=True)
        limited = solve(self.work, self.csv, BINARY, tight=True, max_stereo_range_m=4.)
        self.assertGreater(limited["summary"]["rejected_secondary"], 0)
        self.assertGreater(limited["summary"]["pixels"], len(left))
        with self.assertRaisesRegex(ValueError, "secondary camera support"):
            solve(self.work, self.csv, BINARY, tight=True, max_stereo_range_m=.01)
        with self.assertRaisesRegex(ValueError, "tight stereo"):
            solve(self.work, self.csv, BINARY, self.cal, tight=True, max_stereo_range_m=2.)
        # A 1 mrad roll in the nominal secondary mount should be corrected.
        bad = json.loads(self.cal.read_text())
        bad["rigs"][0]["slots"][1]["q_body_to_sensor_xyzw"] = [
            0, np.cos(.0005), np.sin(.0005), 0]
        (folder/"calibration.json").write_text(json.dumps(bad))
        adjusted = solve(self.work, self.csv, BINARY, tight=True, refine_stereo=True)
        self.assertAlmostEqual(adjusted["summary"]["secondary_rotation_rad"][0], -.001, delta=.0001)
        (folder/"calibration.json").write_text(self.cal.read_text())
        # Inject a slow gyro drift and check the direction of the recovered walk.
        self.csv.write_text("".join(line.replace(",.61,", f",{.61+.004*i/800},")
                                    for i, line in enumerate(lines)))
        noise = self.work/"noise.yaml"
        noise.write_text("gyroscope_noise_density: 0.0001\naccelerometer_noise_density: 0.005\n"
                         "gyroscope_random_walk: 0.001\naccelerometer_random_walk: 0.002\n")
        joint = solve(self.work, self.csv, BINARY, tight=True, noise=noise)
        walk = [p["gyro_bias_rad_s"][2] for p in joint["poses"]]
        self.assertGreater(walk[-1]-walk[0], .002)
        self.csv.write_text("".join(lines))
        for frame in frames:
            frame["C"] = [0., 0., 0.]
        path.write_text(json.dumps(dict(frames=frames)))
        with self.assertRaisesRegex(ValueError, "scale"):
            solve(self.work, self.csv, BINARY, self.cal)


if __name__ == "__main__":
    unittest.main()
