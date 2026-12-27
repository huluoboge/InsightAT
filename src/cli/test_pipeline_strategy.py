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

    def test_default_pipeline(self):
        self.pipeline()
        self.assertEqual(len(self.calls("isat_camera_estimator")), 1)
        self.assertEqual(len(self.calls("isat_seed_eval")), 1)
        sfm = self.calls("isat_incremental_sfm")[0]
        for flag in ("--calibrated-tracks", "--logical-tracks", "--pinhole-direct-match",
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


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--build", required=True)
    args, rest = parser.parse_known_args()
    BUILD = Path(args.build).resolve()
    unittest.main(argv=[sys.argv[0]] + rest)
