"""Exercise real project import and the geometric conventions used by Rig evaluation."""
import csv
import json
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

try:
    import cv2
    import numpy as np
except ImportError:
    sys.exit(77)

from rig_import import CAPTURES, VIDEOS, calibration, synchronize

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "benchmarks/video"))
from rig import evaluate, sensor_pose

SFM = Path(sys.argv.pop(1)).resolve()


def camera():
    return dict(id="wide", camera_model="opencv_fisheye", width=64, height=64,
                fx=25, fy=25, cx=32, cy=32, intrinsics_mode="fixed",
                distortion=dict(k1=0, k2=0, k3=0, k4=0))


def document():
    slots = [dict(id="left", camera_id="wide", center_in_body_m=[0, 0, .015],
                  q_body_to_sensor_xyzw=[0, 0, 0, 1]),
             dict(id="right", camera_id="wide", center_in_body_m=[0, 0, -.015],
                  q_body_to_sensor_xyzw=[0, 1, 0, 0], offset_ms="auto", readout_ms="auto")]
    return dict(schema_version=1, cameras=[camera()],
                rigs=[dict(id=r, body_frame="imu", reference_slot="left", slots=slots)
                      for r in ("A", "B")])


class RigTest(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.work = self.root / "work"
        (self.root / "rig.json").write_text(json.dumps(document()))
        for i in range(5):
            cv2.imwrite(str(self.root / f"帧,{i}.png"), np.full((64, 64), i, np.uint8))

    def invoke(self, *args, ok=True):
        result = subprocess.run([SFM, *args, "-w", self.work], text=True, capture_output=True)
        self.assertEqual(result.returncode == 0, ok, (result.stdout + result.stderr)[-1500:])
        return result

    def load(self, path):
        return json.loads((self.work / path).read_text())

    def import_rows(self, rows, fields=CAPTURES, ok=True):
        csv_file = self.root / "input.csv"
        with csv_file.open("w", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(fields)
            writer.writerows(rows)
        self.invoke("--rig", self.root / "rig.json",
                    "--captures" if fields == CAPTURES else "--videos", csv_file, ok=ok)
        if ok:
            with (self.work / "rig/captures.csv").open() as stream:
                return list(csv.DictReader(stream))

    def test_sparse_import(self):
        t = 1700000000000000001
        rows = [["s", "A", 10, "right", t, "帧,0.png"], ["s", "A", 13, "left", t+3, "帧,1.png"],
                ["s", "A", 13, "right", t+4, "帧,2.png"], ["s", "A", 14, "left", t+5, "lost.jpg"],
                ["s", "B", 10, "left", "", "帧,3.png"], ["s", "B", 20, "left", "", "帧,4.png"]]
        output = self.import_rows(rows)
        images = self.load("images_all.json")["images"]
        self.assertEqual(len(images), 5)
        self.assertEqual(output[0]["timestamp_ns"], str(t))
        for row in output:
            if row["status"] == "missing":
                self.assertEqual(row["image_index"], "")
                continue
            image = images[int(row["image_index"])]
            self.assertTrue(Path(image["path"]).samefile(row["path"]))
            self.assertEqual(image["id"], int(row["image_id"]))
            self.assertEqual(image["camera_id"], int(row["camera_id"]))
        self.assertIn("rig_captures", self.load("result.json")["artifacts"])
        self.import_rows(rows, ok=False)
        self.assertEqual(self.load("images_all.json")["images"], images)
        resumed = self.invoke("--steps", "extract", "--dry-run")
        self.assertIn("rig", resumed.stdout)
        with (self.work / "rig/captures.csv").open("a") as stream:
            stream.write("tampered")
        rejected = self.invoke("--steps", "extract", "--dry-run", ok=False)
        self.assertIn("mapping changed", rejected.stdout + rejected.stderr)

    def test_retry_after_calibration_error(self):
        rows = [["s", "A", i, "left", "", f"帧,{i}.png"] for i in range(3)]
        doc = document()
        del doc["cameras"][0]["distortion"]
        (self.root / "rig.json").write_text(json.dumps(doc))
        self.import_rows(rows, ok=False)
        (self.root / "rig.json").write_text(json.dumps(document()))
        self.assertEqual(len(self.import_rows(rows)), 3)

    def test_invalid(self):
        row = ["s", "A", 1, "left", "", "帧,0.png"]
        self.import_rows([row, row], ok=False)
        self.import_rows([row[:3] + ["unknown", "", "帧,1.png"]], ok=False)
        self.assertFalse((self.work / "rig").exists())
        doc = document()
        doc["rigs"][0]["slots"][1]["q_body_to_sensor_xyzw"] = [0]*4
        with self.assertRaises(ValueError):
            calibration(doc)

    def test_pose(self):
        slot = document()["rigs"][0]["slots"][1]
        body = cv2.Rodrigues(np.array([.3, .5, -.4]))[0]
        center = np.array([1., 2., 3.])
        expected = np.array([.3, -.1, 2.])
        world = center + body.T @ np.array([-.3, -.1, -2.015])
        for sign in (1, -1):
            slot["q_body_to_sensor_xyzw"] = [0, sign, 0, 0]
            r, c = sensor_pose(slot, body, center)
            np.testing.assert_allclose(r @ (world-c), expected, atol=1e-12)
            np.testing.assert_allclose(c + r.T @ expected, world)
            k = np.array([[25., 0., 32.], [0., 25., 32.], [0., 0., 1.]])
            pixels, _ = cv2.fisheye.projectPoints(world.reshape(1, 1, 3), cv2.Rodrigues(r)[0],
                                                  -r @ c, k, np.zeros(4))
            angle = np.arctan2(np.linalg.norm(expected[:2]), expected[2])
            reference = 32 + 25 * angle * expected[:2] / np.linalg.norm(expected[:2])
            np.testing.assert_allclose(pixels.ravel(), reference, atol=1e-10)

    def test_scale(self):
        def trajectory(scale):
            return dict(scale_status="metric", poses=[
                dict(session_id="s", rig_id="A", group_id=i, C=(scale*c).tolist(),
                     R=np.eye(3).tolist()) for i, c in enumerate(np.eye(3))])
        result = evaluate(trajectory(1), trajectory(2))
        self.assertLess(result["sim3"]["rmse_mm"], 1e-8)
        self.assertGreater(result["se3"]["rmse_mm"], 800)
        self.assertAlmostEqual(result["se3"]["scale_error_pct"], 100)

    def test_video_csv(self):
        directory = self.root / "frames"
        directory.mkdir()
        for i in range(5):
            shutil.copy(self.root / f"帧,{i}.png", directory)
        (directory / "frames.csv").write_text("frame,path,timestamp_ns,segment,keyframe\n" +
            "".join(f'{i},"帧,{i}.png",{i*10000000},0,{int(i != 2)}\n' for i in range(5)))
        cam = camera()
        del cam["id"]
        path = self.root / "cam.json"
        path.write_text(json.dumps(dict(schema_version=1, cameras=[cam])))
        args = ["--video", directory, "--camera", path, "--steps", "create"]
        self.invoke(*args)
        frames = self.load("video/frames.json")["frames"]
        self.assertEqual([f["image_index"] for f in frames], [0, 1, None, 2, 3])
        self.assertAlmostEqual(frames[4]["timestamp"], .04)
        (directory / "frames.json").write_text("{}")
        self.invoke(*args, ok=False)

    def test_grouping(self):
        streams = {s: [dict(slot_id=s, timestamp_ns=t) for t in ts]
                   for s, ts in (("a", [0, 100, 200]), ("b", [1, 51, 101, 151, 201]))}
        rows = list(synchronize(streams, "a"))
        self.assertEqual([r["group_id"] for r in rows], list("00122344"))

    @unittest.skipUnless(shutil.which("ffmpeg") and shutil.which("ffprobe"), "requires FFmpeg")
    def test_videos(self):
        video = self.root / "video.mp4"
        subprocess.run(["ffmpeg", "-v", "error", "-f", "lavfi", "-i",
                        "testsrc2=size=64x64:rate=20", "-frames:v", "3", "-c:v", "mpeg4",
                        video], check=True)
        rows = self.import_rows([["s", "A", "left", video, 1],
                                 ["s", "A", "right", video, 1000001]], VIDEOS)
        self.assertEqual([r["group_id"] for r in rows], list("001122"))
        self.assertEqual(sorted(int(r["image_index"]) for r in rows), list(range(6)))
        for row in rows:
            image = self.load("images_all.json")["images"][int(row["image_index"])]
            self.assertEqual(Path(image["path"]).read_bytes(), Path(row["path"]).read_bytes())
        self.assertEqual(int(rows[-1]["timestamp_ns"]), 101000001)


if __name__ == "__main__":
    unittest.main()
