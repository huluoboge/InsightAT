#!/usr/bin/env python3
"""Run the complete pipeline driver with recorded subprocesses and check its contracts."""

import argparse
import json
import os
import re
import shutil
import struct
import subprocess
import sys
import tempfile
import unittest
import zlib
from pathlib import Path

BUILD = Path()
TOOLS = [
    "isat_project", "isat_camera_estimator", "isat_extract", "isat_retrieval_match",
    "isat_match", "isat_cpu_cascade_hashing_match", "isat_gpu_cascade_hashing_match",
    "isat_geo", "isat_geo_cuda", "isat_focal_from_geo", "isat_tracks", "isat_seed_eval",
    "isat_incremental_sfm", "isat_undistort", "isat_export_pinhole_tiles",
]

MOCK = r'''#!/usr/bin/env python3
import json, os, sys
from pathlib import Path

name = Path(sys.argv[0]).name
args = sys.argv[1:]
state_path = Path(os.environ["ISAT_MOCK_STATE"])
state = json.loads(state_path.read_text()) if state_path.exists() else {"groups": {}, "calls": []}
state["calls"].append({"tool": name, "args": args})

def opt(*keys, default=""):
    for k in keys:
        if k in args:
            return args[args.index(k) + 1]
    return default

def save(path, value):
    p = Path(path)
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(json.dumps(value))

def event(data):
    print("ISAT_EVENT " + json.dumps({"type": "mock", "ok": True, "data": data}))

if os.environ.get("ISAT_MOCK_FAIL") == name:
    state_path.write_text(json.dumps(state))
    sys.exit(1)

if name == "isat_project":
    command = args[0]
    if command == "create":
        Path(opt("-p")).write_text("{}")
        state["groups"] = {}
    elif command == "add-group":
        gid = len(state["groups"])
        state["groups"][str(gid)] = {"name": opt("-n"), "images": [], "camera": None}
        event({"group_id": gid})
    elif command == "add-images":
        exts = opt("--ext", default=".jpg,.png").split(",")
        state["groups"][opt("-g")]["images"] = [
            str(p.resolve()) for p in sorted(Path(opt("-i")).iterdir())
            if p.suffix.lower() in exts]
    elif command == "set-camera":
        model = opt("--camera-model", default="brown")
        c = {"camera_model": model, "width": 64, "height": 64 if model != "equirectangular" else 32,
             "parameter_source": "user", "allow_refinement": "--allow-refinement" in args}
        for k in ["fx", "fy", "cx", "cy", "k1", "k2", "k3", "k4", "p1", "p2", "theta_max"]:
            if "--" + k.replace("_", "-") in args:
                c[k] = float(opt("--" + k.replace("_", "-")))
        if opt("--brown-convention") == "opencv":
            c["p1"], c["p2"] = c.get("p2", 0), c.get("p1", 0)
        state["groups"][opt("-g")]["camera"] = c
    elif command == "extract":
        images, cameras = [], []
        for gid, g in state["groups"].items():
            c = g["camera"] or {"camera_model": "brown", "width": 64, "height": 64,
                                "fx": 50, "fy": 50, "cx": 32, "cy": 32,
                                "parameter_source": "exif", "allow_refinement": False}
            cameras.append(c)
            for p in g["images"]:
                images.append({"path": p, "camera_index": int(gid), "camera_id": int(gid)})
        save(opt("-o"), {"images": images, "cameras": cameras})
elif name == "isat_extract":
    Path(opt("-o")).mkdir(parents=True, exist_ok=True)
    (Path(opt("-o")) / "0.isat_feat").write_text("features")
elif name == "isat_retrieval_match":
    save(opt("-o"), {"pairs": [dict(image1_index=i, image2_index=j)
                               for i, j in [(1, 0), (7, 0), (0, 7), (0, 34)]]})
elif name in ("isat_geo", "isat_geo_cuda"):
    save(Path(opt("-o")) / "pairs.json", {"pairs": []})
elif name == "isat_tracks":
    out = Path(opt("-o"))
    out.parent.mkdir(parents=True, exist_ok=True)
    if "--verified-matches-only" not in args:
        out.write_text("tracks")
    (out.parent / (out.stem + ".isat_cg")).write_text("matches")
elif name == "isat_incremental_sfm":
    out = Path(opt("-o"))
    project = json.loads(Path(opt("-p")).read_text())
    save(out / "poses.json", {
        "cameras": project["cameras"],
        "image_to_camera_index": [i["camera_index"] for i in project["images"]],
        "poses": [{"image_index": i, "R": [1, 0, 0, 0, 1, 0, 0, 0, 1], "C": [i, 0, 0]}
                  for i in range(len(project["images"]))]})
    (out / "tracks.isat_tracks").write_text("tracks")
    export = os.environ.get("ISAT_MOCK_COLMAP")
    if export:
        import struct
        model = out / "colmap" / "sparse" / "0"
        model.mkdir(parents=True, exist_ok=True)
        if export == "binary":
            (model / "points3D.bin").write_bytes(struct.pack("<Q", 7))
        else:
            (model / "points3D.txt").write_text(
                "# 3D point list\n" + "".join(f"{i} 0 0 1 0 0 0 0\n" for i in range(7)))
    rr = opt("--final-reregistration", default="off")
    hp = opt("--high-precision-refinement", default="off")
    if rr != "off" or hp != "off":
        save(out / "final_refinement" / "checkpoint" / "checkpoint.json", {})
        save(out / "final_refinement" / "report.json", {
            "options": {"final_reregistration": rr, "high_precision_refinement": hp},
            "detection_initial": {"marked": 1, "images": [{"image": 1, "marked": True}]},
            "reregistration": [{"stage": "final_reregistration", "accepted": 1, "failed": 0}],
            "reregistration_acceptance": {"accepted": True},
            "high_precision_rounds": [{"accepted": False, "reason": "held-out error increased"}],
            "final": {"points": 10}})
elif name == "isat_camera_estimator":
    event({"group_id": 0, "source": "exif"})

state_path.write_text(json.dumps(state))
'''


def png(path, width=64, height=64):
    path.parent.mkdir(parents=True, exist_ok=True)

    def chunk(kind, data):
        return (struct.pack(">I", len(data)) + kind + data +
                struct.pack(">I", zlib.crc32(kind + data) & 0xFFFFFFFF))

    raw = b"".join(b"\x00" + b"\x00\x00\x00" * width for _ in range(height))
    path.write_bytes(b"\x89PNG\r\n\x1a\n" +
                     chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0)) +
                     chunk(b"IDAT", zlib.compress(raw)) + chunk(b"IEND", b""))


def brown(images=None):
    c = {"camera_model": "brown", "width": 64, "height": 64, "fx": 50.0, "fy": 51.0,
         "cx": 32.0, "cy": 31.0,
         "distortion": {"k1": -0.1, "k2": 0.01, "k3": 0.0, "p1": 0.002, "p2": 0.003}}
    if images is not None:
        c["images"] = images
    return c


def fisheye(images=None):
    c = {"camera_model": "opencv_fisheye", "width": 64, "height": 64, "fx": 24.0, "fy": 24.0,
         "cx": 32.0, "cy": 32.0,
         "distortion": {"k1": 0.0, "k2": 0.0, "k3": 0.0, "k4": 0.0}, "theta_max": 1.9}
    if images is not None:
        c["images"] = images
    return c


def equirectangular(width=64, height=32, images=None):
    c = {"camera_model": "equirectangular", "width": width, "height": height}
    if images is not None:
        c["images"] = images
    return c


def value(args, key):
    return args[args.index(key) + 1] if key in args else None


class PipelineTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.help_cache = {}

    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(prefix="isat-pipeline-test-")
        self.root = Path(self.temp.name)
        self.bin = self.root / "bin"
        self.bin.mkdir()
        for name in ("isat_sfm", "isat"):
            shutil.copy2(BUILD / name, self.bin / name)
        for name in TOOLS:
            p = self.bin / name
            p.write_text(MOCK)
            p.chmod(0o755)
        self.images = self.root / "images"
        for i in range(3):
            png(self.images / f"{i}.png")
        self.work = self.root / "work"
        self.state = self.root / "state.json"
        self.camera = self.root / "cameras.json"
        self.write_camera([brown()])
        self.env = dict(os.environ, ISAT_MOCK_STATE=str(self.state))

    def tearDown(self):
        self.temp.cleanup()

    def write_camera(self, cameras):
        self.camera.write_text(json.dumps({"schema_version": 1, "cameras": cameras}))

    def run_cmd(self, tool, args, ok=True):
        p = subprocess.run([str(self.bin / tool)] + [str(a) for a in args],
                           cwd=self.root, env=self.env, text=True,
                           stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        if ok:
            self.assertEqual(p.returncode, 0, p.stdout + "\n" + p.stderr[-6000:])
        else:
            self.assertNotEqual(p.returncode, 0, p.stdout + "\n" + p.stderr[-3000:])
        events = []
        for line in p.stdout.splitlines():
            self.assertTrue(line.startswith("ISAT_EVENT "), line)
            events.append(json.loads(line[len("ISAT_EVENT "):]))
        return p, events

    def pipeline(self, *args, ok=True, input_dir=True):
        command = ["-w", self.work]
        if input_dir:
            command += ["-i", self.images]
        return self.run_cmd("isat_sfm", command + list(args), ok)

    def calls(self, tool=None):
        if not self.state.exists():
            return []
        calls = json.loads(self.state.read_text())["calls"]
        return [c["args"] for c in calls if tool is None or c["tool"] == tool]

    def clear_calls(self):
        if self.state.exists():
            state = json.loads(self.state.read_text())
            state["calls"] = []
            self.state.write_text(json.dumps(state))

    def load(self, name):
        return json.loads((self.work / name).read_text())

    def check_forwarded_options(self):
        for call in json.loads(self.state.read_text())["calls"]:
            tool = call["tool"]
            if tool in ("isat_project",):
                continue
            real = BUILD / tool
            if not real.exists():
                continue
            if tool not in self.help_cache:
                p = subprocess.run([str(real), "--help"], text=True,
                                   stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
                self.help_cache[tool] = set(re.findall(r"--[a-zA-Z0-9][a-zA-Z0-9-]*", p.stdout))
            known = self.help_cache[tool]
            for arg in call["args"]:
                if arg.startswith("--"):
                    self.assertIn(arg, known, f"{tool} does not accept {arg}: {call['args']}")

    def test_video(self):
        # Use the real project importer and mock only computation-heavy stages.
        shutil.copy2(BUILD / "isat_project", self.bin / "isat_project")
        for i in range(3, 72):
            png(self.images / f"{i}.png")
        manifest = self.images / "frames.json"
        rows = [dict(path=f"{71-i}.png", segment=int(i >= 68), frame=i, timestamp=i*.05)
                for i in range(72)]
        rows[2]["path"] = "missing.png"
        manifest.write_text(json.dumps(dict(schema_version=1, frames=rows)))
        args = ["--video", self.images, "--camera", self.camera, "--video-stride", "2",
                "--geometry-backend", "cpu", "--video-pairing", "temporal"]
        self.pipeline(*args, "--dry-run", input_dir=False)
        self.assertFalse(self.work.exists())
        self.pipeline(*args, "--steps", "create,extract,match", input_dir=False)
        self.assertEqual(self.load("pipeline_config.json")["strategy"], "calibrated")
        output = self.load("video/frames.json")
        self.assertEqual(output["frames"][2]["status"], "missing")
        self.assertEqual(output["keyframes"], 35)
        images = self.load("images_all.json")["images"]
        self.assertEqual([Path(i["path"]).name for i in images],
                         [r["path"] for r in rows[::2] if r["frame"] != 2])
        pairs = self.load("match/pairs_retrieve.json")["pairs"]
        self.assertEqual([(p["image1_index"], p["image2_index"]) for p in pairs],
                         [(i, i+d) for i in range(33) for d in (1, 2, 3, 4, 5, 8, 16, 32)
                          if i+d < 33] + [(33, 34)])
        self.assertFalse(self.calls("isat_retrieval_match"))
        self.pipeline("--steps", "match", "--dry-run", input_dir=False)
        self.pipeline("--steps", "match", "--video-stride", "1", input_dir=False, ok=False)
        self.pipeline("--steps", "extract,match", "--video-pairing", "retrieval", input_dir=False)
        self.assertEqual(value(self.calls("isat_retrieval_match")[0], "--min-neighbours"), "0")
        merged = self.load("match/pairs_retrieve.json")["pairs"]
        self.assertEqual(len(merged), len(pairs)+1)
        self.assertTrue(merged[0]["retrieval"] and merged[0]["temporal"])
        self.assertEqual([p["image2_index"] for p in merged if not p["temporal"]], [7])
        rows[1]["timestamp"] = 0
        manifest.write_text(json.dumps(dict(schema_version=1, frames=rows)))
        self.pipeline(*args, "--dry-run", input_dir=False, ok=False)

    def test_video_panorama(self):
        # Ordered equirectangular frames stay on the default spherical pipeline.
        shutil.copy2(BUILD / "isat_project", self.bin / "isat_project")
        for path in self.images.glob("*.png"):
            path.unlink()
        for i in range(12):
            png(self.images / f"{i:04d}.png", 64, 32)
        self.write_camera([equirectangular()])
        args = ["--video", self.images, "--camera", self.camera, "--video-pairing", "temporal"]
        self.pipeline(*args, "--dry-run", input_dir=False)
        self.assertFalse(self.work.exists())
        self.pipeline(*args, "--steps", "create,extract,match", input_dir=False)
        config = self.load("pipeline_config.json")
        self.assertEqual(config["strategy"], "default")
        self.assertEqual(config["final_reregistration"], "off")
        self.assertEqual(config["high_precision_refinement"], "off")
        cameras = self.load("images_all.json")["cameras"]
        self.assertEqual(cameras[0]["camera_model"], "equirectangular")
        self.assertEqual((cameras[0]["width"], cameras[0]["height"]), (64, 32))
        pairs = self.load("match/pairs_retrieve.json")["pairs"]
        self.assertEqual([(p["image1_index"], p["image2_index"]) for p in pairs],
                         [(i, i + d) for i in range(12) for d in (1, 2, 3, 4, 5, 8)
                          if i + d < 12])
        self.assertFalse(self.calls("isat_retrieval_match"))
        self.pipeline("--steps", "extract,match", "--dry-run", input_dir=False)
        self.assertEqual(self.load("pipeline_config.json")["strategy"], "default")
        self.pipeline(*args, input_dir=False)
        geo = self.calls("isat_geo")[0]
        self.assertIn("--spherical-forward-low-parallax", geo)
        self.assertIn("--use-stored-relative-poses", self.calls("isat_seed_eval")[0])
        self.assertIn("--use-stored-relative-poses", self.calls("isat_incremental_sfm")[0])
        self.check_forwarded_options()
        self.assertEqual(self.load("pipeline_config.json")["strategy"], "default")

        self.pipeline(*args, "--refine", "on", "--dry-run", input_dir=False, ok=False)
        self.pipeline(*args, "--strategy", "calibrated", "--dry-run", input_dir=False, ok=False)
        self.write_camera([equirectangular(64, 31)])
        self.pipeline(*args, "--dry-run", input_dir=False, ok=False)
        self.write_camera([equirectangular()])
        png(self.images / "bad.png", 64, 64)
        self.pipeline(*args, "--dry-run", input_dir=False, ok=False)

    def test_video_external_selection(self):
        shutil.copy2(BUILD / "isat_project", self.bin / "isat_project")
        source = self.root / "selection.json"
        frames = [dict(path=f"{i}.png", keyframe=i != 1) for i in (2, 1, 0)]
        source.write_text(json.dumps(dict(schema_version=1, frames=frames)))
        args = ["--video", self.images, "--video-manifest", source, "--camera", self.camera,
                "--geometry-backend", "cpu", "--steps", "create"]
        self.pipeline(*args, "--video-stride", "2", input_dir=False, ok=False)
        self.pipeline(*args, input_dir=False)
        self.assertEqual([Path(p["path"]).name for p in self.load("images_all.json")["images"]],
                         ["2.png", "0.png"])
        self.pipeline("--steps", "extract", "--dry-run", input_dir=False)
        frames[1]["keyframe"] = True
        source.write_text(json.dumps(dict(schema_version=1, frames=frames)))
        self.pipeline("--steps", "extract", "--dry-run", input_dir=False, ok=False)

    def test_video_sequential(self):
        for i in (0, 2, 3, 4, 5):
            (self.root / f"{i}.isat_feat").touch()
        manifest = self.root / "frames.json"
        manifest.write_text(json.dumps(dict(frames=[
            dict(path=f"{i}.png", image_index=i, keyframe=True, segment=int(i >= 4))
            for i in range(6)])))
        output = self.root / "pairs.json"
        subprocess.run([BUILD / "isat_retrieve", "-i", manifest, "-f", self.root, "-o", output,
                        "--strategy", "sequential", "--window", "2"], check=True)
        self.assertEqual(sorted((p["image1_index"], p["image2_index"])
                                for p in json.loads(output.read_text())["pairs"]),
                         [(0, 2), (0, 3), (2, 3), (4, 5)])

    def test_default_pipeline(self):
        self.pipeline()
        self.assertEqual(len(self.calls("isat_camera_estimator")), 1)
        self.assertEqual(len(self.calls("isat_seed_eval")), 1)
        sfm = self.calls("isat_incremental_sfm")[0]
        self.assertIn("--hierarchical-uf", self.calls("isat_tracks")[0])
        self.assertIn("--logical-tracks", self.calls("isat_seed_eval")[0])
        self.assertIn("--logical-tracks", sfm)
        for flag in ("--calibrated-tracks", "--pinhole-direct-match",
                     "--final-reregistration", "--high-precision-refinement", "--fix-intrinsics"):
            self.assertNotIn(flag, sfm)
        self.assertFalse((self.work / "pipeline_config.json").exists())
        self.assertEqual(self.load("result.json")["status"], "completed")
        self.check_forwarded_options()

    def test_default_postprocessing_full_pipeline(self):
        self.pipeline("--refine", "on")
        seed = self.calls("isat_seed_eval")[0]
        self.assertNotIn("--final-reregistration", seed)
        self.assertNotIn("--high-precision-refinement", seed)
        sfm = self.calls("isat_incremental_sfm")[0]
        self.assertEqual(value(sfm, "--final-reregistration"), "on")
        self.assertEqual(value(sfm, "--high-precision-refinement"), "on")
        self.assertEqual(value(sfm, "--final-refinement-auto-intrinsics"), "on")
        self.assertNotIn("--calibrated-tracks", sfm)
        self.assertNotIn("--calibrated-tracks", self.calls("isat_tracks")[0])
        self.assertIn("--hierarchical-uf", self.calls("isat_tracks")[0])
        self.assertIn("--logical-tracks", sfm)
        result = self.load("result.json")
        self.assertEqual(result["postprocessing"]["refinement"]["status"], "rolled_back")
        self.assertTrue(result["warnings"])
        self.check_forwarded_options()

    def test_legacy_refinement_flags(self):
        self.pipeline("--final-reregistration", "record", "--high-precision-refinement", "off")
        self.assertNotIn("--final-reregistration", self.calls("isat_seed_eval")[0])
        self.assertEqual(value(self.calls("isat_incremental_sfm")[0], "--final-reregistration"),
                         "record")
        self.check_forwarded_options()

    def test_calibrated_fisheye_resume_and_cleanup(self):
        self.write_camera([fisheye()])
        self.pipeline("--camera", self.camera, "--geometry-backend", "cpu")
        self.assertFalse(self.calls("isat_camera_estimator"))
        self.assertFalse(self.calls("isat_focal_from_geo"))
        self.assertIn("--calibrated-mixed", self.calls("isat_geo")[0])
        self.assertIn("--calibrated-tracks", self.calls("isat_tracks")[0])
        self.assertIn("--logical-tracks", self.calls("isat_seed_eval")[0])
        sfm = self.calls("isat_incremental_sfm")[0]
        self.assertIn("--fix-intrinsics", sfm)
        self.assertEqual(value(sfm, "--high-precision-refinement"), "on")
        self.check_forwarded_options()

        poses = self.load("incremental_sfm/poses.json")
        for c in poses["cameras"]:
            c.pop("theta_max", None)
        (self.work / "incremental_sfm" / "poses.json").write_text(json.dumps(poses))
        (self.work / "result.json").unlink()
        _, events = self.run_cmd("isat", ["inspect-result", "--work", self.work])
        self.assertEqual(events[0]["data"]["cameras"][0]["final"]["theta_max"], 1.9)

        self.clear_calls()
        self.pipeline("--steps", "final_refinement", "--final-reregistration", "off",
                      "--high-precision-refinement", "on", input_dir=False)
        self.assertFalse(self.calls("isat_extract"))
        sfm = self.calls("isat_incremental_sfm")[0]
        self.assertTrue(value(sfm, "--final-refinement-resume").endswith("checkpoint"))
        self.assertEqual(value(sfm, "--final-reregistration"), "off")
        self.check_forwarded_options()

        (self.work / "tracks" / "tracks.isat_cg").unlink()
        self.clear_calls()
        self.pipeline("--steps", "final_refinement", "--refine", "on", input_dir=False)
        self.assertIn("--verified-matches-only", self.calls("isat_tracks")[0])

        changed = fisheye()
        changed["fx"] = 25
        self.write_camera([changed])
        p, _ = self.pipeline("--steps", "tracks", "--camera", self.camera, ok=False)
        self.assertEqual(p.returncode, 2)
        self.assertTrue((self.work / "result.json").exists())
        self.assertTrue((self.work / "incremental_sfm" / "poses.json").exists())

        self.pipeline("--steps", "tracks", "--clean-from", "sfm")
        self.assertFalse((self.work / "incremental_sfm").exists())
        self.pipeline("--rebuild", "--camera", self.camera, "--geometry-backend", "cpu")
        self.assertEqual(self.load("images_all.json")["cameras"][0]["fx"], 25)

    def test_mixed_cameras_and_queries(self):
        shutil.rmtree(self.images)
        for i in range(2):
            png(self.images / "front" / f"{i}.png")
            png(self.images / "side" / f"{i}.png")
        png(self.images / "root.png")
        self.write_camera([brown("front"), fisheye("side"), brown(".")])
        _, events = self.run_cmd("isat", ["validate-camera", "--input", self.images,
                                         "--camera", self.camera])
        self.assertTrue(events[0]["data"]["valid"])
        _, events = self.pipeline("--camera", self.camera, "--geometry-backend", "cpu",
                                  "--dry-run")
        self.assertEqual(events[-1]["data"]["pipeline"]["strategy"], "calibrated")
        self.assertFalse(self.work.exists())

        self.pipeline("--camera", self.camera, "--geometry-backend", "cpu", "--refine", "off")
        project = self.load("images_all.json")
        self.assertEqual(len(project["images"]), 5)
        self.assertEqual([c["camera_model"] for c in project["cameras"]],
                         ["brown", "opencv_fisheye", "brown"])
        self.assertEqual(project["cameras"][0]["p1"], 0.003)
        self.assertEqual(project["cameras"][0]["p2"], 0.002)
        self.check_forwarded_options()

        self.pipeline("--steps", "final_refinement", "--refine", "on", input_dir=False)
        _, events = self.run_cmd("isat", ["inspect-dataset", "--input", self.images])
        self.assertEqual(len(events[0]["data"]["groups"]), 3)
        _, events = self.run_cmd("isat", ["inspect-work", "--work", self.work])
        self.assertEqual(events[0]["data"]["strategy"], "calibrated")
        _, events = self.run_cmd("isat", ["inspect-result", "--work", self.work,
                                         "--images", "flagged", "--limit", "1"])
        self.assertEqual(events[0]["data"]["images"][0]["image_index"], 1)
        result = self.load("result.json")
        self.assertEqual(result["cameras"][0]["final"]["distortion"]["p1"], 0.002)

    def test_job_priority_and_gui(self):
        self.work.mkdir()
        (self.work / "isat_pipeline_options.json").write_text(
            json.dumps({"strategy": "calibrated", "camera": str(self.camera), "refine": "off"}))
        job_dir = self.root / "jobs"
        job_dir.mkdir()
        shutil.copy(self.camera, job_dir / "camera.json")
        job = job_dir / "job.json"
        job.write_text(json.dumps({"input": "../images", "work": "../work",
                                   "camera": "camera.json", "refine": "record",
                                   "geometry_backend": "cpu", "undistort": False}))
        _, events = self.run_cmd("isat_sfm", ["--params", job, "--dry-run"])
        config = events[-1]["data"]["pipeline"]
        self.assertEqual(config["final_reregistration"], "record")
        self.assertEqual(config["configuration_sources"]["final_reregistration"], "params")
        _, events = self.run_cmd("isat_sfm", ["--params", job, "--refine", "on", "--dry-run"])
        self.assertEqual(events[-1]["data"]["pipeline"]["high_precision_refinement"], "on")
        self.run_cmd("isat_sfm", ["--params", job])
        self.assertEqual(self.load("pipeline_config.json")["final_reregistration"], "record")
        _, events = self.pipeline("--steps", "undistort", "--dry-run", input_dir=False)
        self.assertEqual(events[-1]["data"]["pipeline"]["final_reregistration"], "record")

        job.write_text(json.dumps({"input": str(self.images), "work": str(self.work),
                                   "strategy": "calibrated", "unknown": 1}))
        p, _ = self.run_cmd("isat_sfm", ["--params", job, "--dry-run"], ok=False)
        self.assertEqual(p.returncode, 2)

    def test_existing_task(self):
        self.pipeline("--steps", "create")
        self.clear_calls()
        self.pipeline("--existing-task", "--camera", self.camera, "--geometry-backend", "cpu",
                      input_dir=False)
        self.assertFalse(self.calls("isat_project"))
        self.assertIn("--calibrated-tracks", self.calls("isat_incremental_sfm")[0])

        # The GUI continues to write only its original options.
        shutil.rmtree(self.work)
        self.pipeline("--steps", "create")
        (self.work / "isat_pipeline_options.json").write_text(
            json.dumps({"fix_intrinsics": True, "camera_mode": "manual"}))
        self.clear_calls()
        self.pipeline("--existing-task", input_dir=False)
        self.assertIn("--fix-intrinsics", self.calls("isat_incremental_sfm")[0])
        self.assertFalse((self.work / "pipeline_config.json").exists())

    def test_gui_continues_calibrated_work(self):
        self.root = self.root.resolve()
        self.images = self.images.resolve()
        self.pipeline("--camera", self.camera, "--geometry-backend", "cpu")
        self.clear_calls()
        self.pipeline("--existing-task", "--steps", "undistort", input_dir=False)
        self.assertEqual(self.load("pipeline_config.json")["strategy"], "calibrated")
        self.pipeline("--steps", "undistort", input_dir=False)
        self.assertTrue((self.work / "incremental_sfm" / "poses.json").exists())

        png(self.images / "extra.png")
        p, _ = self.pipeline("--steps", "undistort", ok=False, input_dir=False)
        self.assertEqual(p.returncode, 2)
        self.assertTrue((self.work / "incremental_sfm" / "poses.json").exists())

    def test_invalid_inputs(self):
        cases = []
        c = brown()
        c["width"] = 65
        cases.append(c)
        c = brown()
        del c["distortion"]["k1"]
        cases.append(c)
        c = brown()
        c["intrinsics_mode"] = "auto"
        cases.append(c)
        c = fisheye()
        c["distortion"]["k1"] = -2
        cases.append(c)
        cases.append({"camera_model": "equirectangular", "width": 64, "height": 32})
        for c in cases:
            self.write_camera([c])
            p, _ = self.pipeline("--camera", self.camera, ok=False)
            self.assertEqual(p.returncode, 2, c)
        self.write_camera([brown()])
        self.pipeline("--camera", self.camera, "--focal-from-geo", "always", ok=False)
        self.pipeline("--camera", self.camera, "--strategy", "default", ok=False)
        c = brown()
        c["intrinsics_mode"] = "refine"
        self.write_camera([c])
        self.pipeline("--camera", self.camera, "--fix-intrinsics", ok=False)
        self.assertFalse(self.calls())

    def test_fisheye_colmap_point_count(self):
        self.write_camera([fisheye()])
        for export in ("binary", "text"):
            with self.subTest(export=export):
                shutil.rmtree(self.work, ignore_errors=True)
                self.env["ISAT_MOCK_COLMAP"] = export
                self.pipeline("--camera", self.camera, "--geometry-backend", "cpu",
                              "--refine", "off")
                self.assertEqual(self.load("result.json")["sparse_points"], 7)

    def test_failure_manifest(self):
        self.env["ISAT_MOCK_FAIL"] = "isat_tracks"
        self.pipeline("--camera", self.camera, "--geometry-backend", "cpu", ok=False)
        result = self.load("result.json")
        self.assertEqual(result["status"], "failed")
        self.assertEqual(result["failed_step"], "tracks")
        self.assertEqual(result["code"], "run_failed")

    def test_discovery(self):
        _, events = self.run_cmd("isat", ["describe", "isat_sfm"])
        described = set()
        for arg in events[0]["data"]["args"]:
            described.add(arg["name"].split("/")[-1])
        _, actual = self.run_cmd("isat_sfm", ["--describe-options"])
        for option in actual[0]["data"]["options"]:
            self.assertIn("--" + option["name"], described)
        _, events = self.run_cmd("isat", ["catalog"])
        names = {t["name"] for t in events[0]["data"]["tools"]}
        self.assertIn("isat_export_pinhole_tiles", names)
        self.assertIn("calibrated", events[0]["data"]["pipeline"]["strategies"])
        _, events = self.run_cmd("isat", ["camera-schema"])
        self.assertTrue(events[0]["ok"])

        short = subprocess.run([str(self.bin / "isat_sfm"), "--help"], text=True,
                               stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        full = subprocess.run([str(self.bin / "isat_sfm"), "--help-all"], text=True,
                              stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        self.assertEqual(short.returncode, 0)
        self.assertIn("--camera", short.stdout)
        self.assertNotIn("--nms-max-per-cell", short.stdout)
        self.assertIn("--nms-max-per-cell", full.stdout)


    def test_changed_input_images_require_create(self):
        for initial in (["--steps", "create"], []):
            for change in ("add", "remove", "directory"):
                with self.subTest(initial=initial, change=change):
                    shutil.rmtree(self.work, ignore_errors=True)
                    shutil.rmtree(self.images, ignore_errors=True)
                    for i in range(3):
                        png(self.images / f"{i}.png")
                    self.pipeline("--camera", self.camera, "--geometry-backend", "cpu", *initial)
                    other = self.root / "other-images"
                    shutil.rmtree(other, ignore_errors=True)
                    if change == "add":
                        png(self.images / "3.png")
                        source = self.images
                    elif change == "remove":
                        (self.images / "2.png").unlink()
                        source = self.images
                    else:
                        shutil.copytree(self.images, other)
                        source = other
                    before_project = (self.work / "images_all.json").read_bytes()
                    before_config = (self.work / "pipeline_config.json").read_bytes()
                    for options in (["--steps", "extract"],
                                    ["--steps", "extract", "--rebuild"],
                                    ["--steps", "extract", "--clean-from", "features"],
                                    ["--steps", "extract", "--dry-run"]):
                        p, _ = self.run_cmd(
                            "isat_sfm", ["-w", self.work, "-i", source] + options, ok=False)
                        self.assertEqual(p.returncode, 2)
                        self.assertIn("create", p.stderr)
                        self.assertEqual((self.work / "images_all.json").read_bytes(),
                                         before_project)
                        self.assertEqual((self.work / "pipeline_config.json").read_bytes(),
                                         before_config)
                    self.run_cmd("isat_sfm", ["-w", self.work, "-i", source,
                                              "--steps", "create,extract"])
                    expected = sorted(str(p.resolve()) for p in source.iterdir())
                    actual = sorted(str(Path(i["path"]).resolve())
                                    for i in self.load("images_all.json")["images"])
                    self.assertEqual(actual, expected)
                    self.assertEqual(self.load("pipeline_config.json")["image_count"],
                                     len(expected))

    def prepare_existing_calibrated_task(self):
        self.pipeline("--steps", "create")
        project = self.load("images_all.json")
        camera = {"camera_model": "brown", "width": 64, "height": 64,
                  "fx": 50.0, "fy": 51.0, "cx": 32.0, "cy": 31.0,
                  "parameter_source": "user", "allow_refinement": False}
        project["cameras"] = [dict(camera), dict(camera, fx=60.0)]
        for i, image in enumerate(project["images"]):
            image["camera_index"] = 0 if i < 2 else 1
        self.save_project(project)
        self.pipeline("--existing-task", "--strategy", "calibrated",
                      "--geometry-backend", "cpu", input_dir=False)

    def save_project(self, project):
        (self.work / "images_all.json").write_text(json.dumps(project))

    def test_existing_task_camera_changes_invalidate_pipeline(self):
        self.prepare_existing_calibrated_task()
        original = self.load("images_all.json")
        config = self.load("pipeline_config.json")
        self.assertIsNone(config["camera_document"])
        self.assertIn("project_cameras_sha256", config)

        # Re-exporting the same project changes only metadata.
        reexported = json.loads(json.dumps(original))
        reexported["metadata"] = {"exported_at": 123, "task_id": 4}
        self.save_project(reexported)
        self.pipeline("--existing-task", "--steps", "undistort", input_dir=False)

        def focal(p):
            p["cameras"][0]["fx"] = 70.0

        def distortion(p):
            p["cameras"][0]["k1"] = -0.05

        def mapping(p):
            p["images"][0]["camera_index"] = 1

        for mutate in (focal, distortion, mapping):
            with self.subTest(change=mutate.__name__):
                changed = json.loads(json.dumps(original))
                mutate(changed)
                self.save_project(changed)
                before = (self.work / "pipeline_config.json").read_bytes()
                for step in ("match", "tracks", "incremental_sfm", "final_refinement"):
                    p, _ = self.pipeline("--existing-task", "--steps", step,
                                         ok=False, input_dir=False)
                    self.assertEqual(p.returncode, 2)
                    self.assertIn("project cameras", p.stderr)
                    self.assertEqual((self.work / "pipeline_config.json").read_bytes(), before)
                    self.assertTrue((self.work / "incremental_sfm" / "poses.json").exists())
        self.clear_calls()
        self.pipeline("--existing-task", "--steps", "extract,match,tracks,incremental_sfm",
                      input_dir=False)
        self.assertEqual(self.load("result.json")["status"], "completed")
        self.assertNotEqual(self.load("pipeline_config.json")["project_cameras_sha256"],
                            config["project_cameras_sha256"])

        # Changing only whether a camera may be refined requires a new reconstruction.
        project = self.load("images_all.json")
        project["cameras"][0]["allow_refinement"] = True
        self.save_project(project)
        p, _ = self.pipeline("--existing-task", "--steps", "final_refinement",
                             ok=False, input_dir=False)
        self.assertEqual(p.returncode, 2)
        self.pipeline("--existing-task", "--steps", "incremental_sfm", input_dir=False)
        self.assertEqual(self.load("result.json")["status"], "completed")

    def inspect_work(self):
        _, events = self.run_cmd("isat", ["inspect-work", "--work", self.work])
        return events[0]["data"]

    def test_rerunning_upstream_stage_marks_downstream_stale(self):
        downstream = {
            "create": ["extract", "match", "tracks", "seed_eval", "incremental_sfm",
                       "final_refinement"],
            "extract": ["match", "tracks", "seed_eval", "incremental_sfm", "final_refinement"],
            "match": ["tracks", "seed_eval", "incremental_sfm", "final_refinement"],
            "tracks": ["seed_eval", "incremental_sfm", "final_refinement"],
        }
        for stage, expected in downstream.items():
            with self.subTest(stage=stage):
                shutil.rmtree(self.work, ignore_errors=True)
                self.pipeline("--camera", self.camera, "--geometry-backend", "cpu")
                self.assertEqual(self.load("result.json")["status"], "completed")

                self.pipeline("--steps", stage, "--dry-run")
                self.assertEqual(self.load("result.json")["status"], "completed")
                self.assertFalse((self.work / "pipeline_stages.json").exists())

                # Skipping an intermediate stage in the same run must also be rejected.
                gap = {"create": "create,match", "extract": "extract,tracks",
                       "match": "match,incremental_sfm", "tracks": "tracks,undistort"}[stage]
                self.clear_calls()
                p, _ = self.pipeline("--steps", gap, ok=False)
                self.assertEqual(p.returncode, 2)
                self.assertIn("stale", p.stderr)
                self.assertFalse(self.calls())
                self.assertEqual(self.load("result.json")["status"], "completed")
                self.assertFalse((self.work / "pipeline_stages.json").exists())

                self.pipeline("--steps", stage)
                result = self.load("result.json")
                self.assertEqual(result["status"], "partial")
                self.assertEqual(set(result["stale_steps"]), set(expected))
                self.assertEqual(result["registered_images"], 0)
                self.assertEqual(result["sparse_points"], 0)
                self.assertNotIn("poses", result["artifacts"])
                self.assertTrue(result["warnings"])

                work = self.inspect_work()
                self.assertEqual(work["resume_from"], expected[0])
                # Earlier valid stages remain resumable, but stale downstream stages do not.
                self.assertIn(expected[0], work["resumable_steps"])
                for stale_stage in expected[1:]:
                    # Seed evaluation is optional; reconstruction can start directly from tracks.
                    if stage == "tracks" and stale_stage == "incremental_sfm":
                        self.assertIn(stale_stage, work["resumable_steps"])
                    else:
                        self.assertNotIn(stale_stage, work["resumable_steps"])
                self.assertFalse(work["stages"]["incremental_sfm"])
                self.assertEqual(work["result_status"], "partial")
                _, events = self.run_cmd("isat", ["inspect-result", "--work", self.work],
                                         ok=False)
                self.assertEqual(events[0]["data"]["status"], "partial")

                self.clear_calls()
                blocked = "undistort" if stage == "tracks" else "incremental_sfm"
                p, _ = self.pipeline("--steps", blocked, ok=False)
                self.assertEqual(p.returncode, 2)
                self.assertIn("stale", p.stderr)
                self.assertFalse(self.calls())
                self.pipeline("--steps", "final_refinement", ok=False)

                # A later partial run keeps the remaining stages stale.
                remaining = [s for s in expected if s != "final_refinement"]
                self.pipeline("--steps", remaining[0])
                self.assertEqual(self.load("result.json")["status"], "partial")
                self.pipeline("--steps", ",".join(remaining[1:]))
                result = self.load("result.json")
                self.assertEqual(result["status"], "completed")
                self.assertNotIn("stale_steps", result)
                self.assertFalse((self.work / "pipeline_stages.json").exists())
                self.assertIn("undistort", self.inspect_work()["resumable_steps"])

    def test_failed_rerun_keeps_stages_stale(self):
        self.pipeline("--camera", self.camera, "--geometry-backend", "cpu")
        self.env["ISAT_MOCK_FAIL"] = "isat_extract"
        self.pipeline("--steps", "extract", ok=False)
        result = self.load("result.json")
        self.assertEqual(result["status"], "failed")
        self.assertIn("extract", result["stale_steps"])
        self.assertIn("incremental_sfm", result["stale_steps"])
        del self.env["ISAT_MOCK_FAIL"]
        self.pipeline("--steps", "match", ok=False)
        self.pipeline("--steps", "extract,match,tracks,seed_eval,incremental_sfm")
        self.assertEqual(self.load("result.json")["status"], "completed")

    def test_postprocessing_change_requires_reconstruction_or_refinement(self):
        self.pipeline("--camera", self.camera, "--geometry-backend", "cpu")
        before = (self.work / "pipeline_config.json").read_bytes()
        for steps in ("undistort", "seed_eval"):
            p, _ = self.pipeline("--steps", steps, "--refine", "off", ok=False)
            self.assertEqual(p.returncode, 2)
            self.assertIn("postprocessing", p.stderr)
            self.assertEqual((self.work / "pipeline_config.json").read_bytes(), before)
            self.assertEqual(self.load("result.json")["status"], "completed")

        self.pipeline("--steps", "tracks", "--refine", "off")
        result = self.load("result.json")
        self.assertEqual(result["status"], "partial")
        self.assertEqual(result["postprocessing"]["reregistration"]["status"], "off")
        self.assertEqual(result["postprocessing"]["refinement"]["status"], "off")
        self.assertEqual(self.inspect_work()["postprocessing_status"], "stale")

        self.pipeline("--steps", "seed_eval,incremental_sfm")
        result = self.load("result.json")
        self.assertEqual(result["status"], "completed")
        self.assertEqual(result["postprocessing"]["refinement"]["status"], "off")
        self.assertFalse((self.work / "incremental_sfm" / "final_refinement").exists())

        self.pipeline("--steps", "final_refinement", "--refine", "on")
        self.assertEqual(self.load("result.json")["status"], "completed")

    def test_new_camera_document_replaces_saved_intrinsics_override(self):
        for source in ("cli", "params", "inline"):
            for mode in ("fixed", None):
                with self.subTest(source=source, mode=mode):
                    shutil.rmtree(self.work, ignore_errors=True)
                    self.write_camera([brown()])
                    self.pipeline("--steps", "create", "--camera", self.camera,
                                  "--geometry-backend", "cpu", "--allow-refinement")
                    config = self.load("pipeline_config.json")
                    self.assertEqual(config["camera_document"]["cameras"][0]["intrinsics_mode"],
                                     "fixed")
                    self.assertEqual(
                        config["effective_camera_document"]["cameras"][0]["intrinsics_mode"],
                        "refine")
                    self.assertTrue(config["allow_refinement_override"])

                    # Resuming without a new document retains the saved override.
                    self.pipeline("--steps", "extract")
                    self.assertTrue(self.load("images_all.json")["cameras"][0]["allow_refinement"])

                    camera = brown()
                    if mode is not None:
                        camera["intrinsics_mode"] = mode
                    self.write_camera([camera])
                    args = ["--rebuild", "--steps", "create"]
                    if source == "cli":
                        args += ["--camera", self.camera]
                    else:
                        job = {"input": str(self.images), "work": str(self.work)}
                        if source == "params":
                            job["camera"] = str(self.camera)
                        else:
                            job["cameras"] = [camera]
                        job_path = self.root / "job.json"
                        job_path.write_text(json.dumps(job))
                        args += ["--params", job_path]
                    self.pipeline(*args)
                    self.assertFalse(
                        self.load("images_all.json")["cameras"][0]["allow_refinement"])
                    config = self.load("pipeline_config.json")
                    self.assertTrue(config["fix_intrinsics"])
                    self.assertFalse(config["allow_refinement_override"])
                    self.assertIsNone(config["intrinsics_override"])
                    self.pipeline("--steps", "extract")
                    self.assertFalse(
                        self.load("images_all.json")["cameras"][0]["allow_refinement"])

        # An override supplied with the new document still takes precedence.
        self.pipeline("--rebuild", "--steps", "create", "--camera", self.camera,
                      "--allow-refinement")
        self.assertTrue(self.load("images_all.json")["cameras"][0]["allow_refinement"])
        job_path = self.root / "job.json"
        job_path.write_text(json.dumps({"input": str(self.images), "work": str(self.work),
                                        "camera": str(self.camera)}))
        self.pipeline("--rebuild", "--steps", "create", "--params", job_path,
                      "--allow-refinement")
        self.assertTrue(self.load("images_all.json")["cameras"][0]["allow_refinement"])

        # A saved fixed override must not conflict with a newly supplied refinable camera.
        self.pipeline("--rebuild", "--steps", "create", "--camera", self.camera,
                      "--fix-intrinsics")
        camera = brown()
        camera["intrinsics_mode"] = "refine"
        self.write_camera([camera])
        self.pipeline("--rebuild", "--steps", "create", "--camera", self.camera)
        self.assertTrue(self.load("images_all.json")["cameras"][0]["allow_refinement"])

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--build", required=True)
    args, rest = parser.parse_known_args()
    BUILD = Path(args.build).resolve()
    unittest.main(argv=[sys.argv[0]] + rest)
