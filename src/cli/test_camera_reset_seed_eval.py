#!/usr/bin/env python3
"""Regression tests for resetting cameras to automatic estimation and counting seed points."""

import argparse
import json
import os
import shutil
import struct
import subprocess
import sys
import tempfile
import unittest
import zlib
from pathlib import Path

BUILD = Path()


def png(path, width=64, height=64):
    def chunk(kind, data):
        return (struct.pack(">I", len(data)) + kind + data +
                struct.pack(">I", zlib.crc32(kind + data) & 0xFFFFFFFF))

    raw = b"".join(b"\x00" + b"\x00\x00\x00" * width for _ in range(height))
    path.write_bytes(b"\x89PNG\r\n\x1a\n" +
                     chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0)) +
                     chunk(b"IDAT", zlib.compress(raw)) + chunk(b"IEND", b""))


class Base(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(prefix="isat-camera-seed-")
        self.root = Path(self.temp.name)

    def tearDown(self):
        self.temp.cleanup()

    def run_tool(self, tool, *args, ok=True):
        p = subprocess.run([str(BUILD / tool)] + [str(a) for a in args],
                           cwd=self.root, text=True, stdout=subprocess.PIPE,
                           stderr=subprocess.PIPE)
        if ok:
            self.assertEqual(p.returncode, 0, p.stdout + "\n" + p.stderr[-4000:])
        else:
            self.assertNotEqual(p.returncode, 0, p.stdout + "\n" + p.stderr[-4000:])
        events = [json.loads(line[len("ISAT_EVENT "):])
                  for line in p.stdout.splitlines() if line.startswith("ISAT_EVENT ")]
        return p, events


class CameraResetTest(Base):
    def setUp(self):
        super().setUp()
        self.images = self.root / "images"
        self.images.mkdir()
        for i in range(3):
            png(self.images / f"{i}.png")
        self.project = self.root / "project.iat"
        self.run_tool("isat_project", "create", "-p", self.project)
        _, events = self.run_tool("isat_project", "add-group", "-p", self.project, "-n", "g")
        self.group = next(e["data"]["group_id"] for e in events
                          if "group_id" in e.get("data", {}))
        self.run_tool("isat_project", "add-images", "-p", self.project, "-g", self.group,
                      "-i", self.images, "--ext", ".png")
        self.sensor = BUILD / "data" / "config" / "camera_sensor_database.txt"

    def set_camera(self, model, refine=False):
        args = ["set-camera", "-p", self.project, "-g", self.group,
                "--camera-model", model, "--fx", "120", "--fy", "125",
                "--cx", "30", "--cy", "33", "--k1", "-0.1", "--k2", "0.02"]
        if model == "opencv_fisheye":
            args += ["--k3", "0.001", "--k4", "0.0001", "--theta-max", "1.5",
                     "--image-circle-cx", "32", "--image-circle-cy", "32",
                     "--image-circle-radius", "30"]
        else:
            args += ["--k3", "0.003", "--p1", "0.001", "--p2", "0.002"]
        if refine:
            args.append("--allow-refinement")
        self.run_tool("isat_project", *args)

    def estimate(self, *args, ok=True):
        options = ["-p", self.project, "-a", *args]
        if self.sensor.exists():
            options += ["-d", self.sensor]
        return self.run_tool("isat_camera_estimator", *options, ok=ok)

    def export(self):
        _, events = self.run_tool("isat_project", "create-at-task", "-p", self.project)
        task = next(e["data"]["task_id"] for e in events if "task_id" in e.get("data", {}))
        out = self.root / "images_all.json"
        self.run_tool("isat_project", "extract", "-p", self.project, "-t", task,
                      "-o", out, "-a")
        return json.loads(out.read_text())["cameras"]

    @staticmethod
    def estimates(events):
        return [e["data"] for e in events if e.get("type") == "camera_estimator.estimate"]

    def test_default_estimator_preserves_fixed_user_camera(self):
        self.set_camera("brown")
        _, events = self.estimate("--auto-split")
        data = self.estimates(events)
        self.assertEqual(len(data), 1)
        self.assertFalse(data[0]["written_to_project"])
        camera = self.export()[0]
        self.assertEqual(camera["fx"], 120)
        self.assertEqual(camera["parameter_source"], "user")
        self.assertEqual(camera["k1"], -0.1)

    def test_reset_replaces_manual_cameras(self):
        for model in ("brown", "opencv_fisheye"):
            for split in (True, False):
                for refine in (False, True):
                    with self.subTest(model=model, split=split, refine=refine):
                        self.set_camera(model, refine)
                        _, events = self.estimate("--reset-cameras",
                                                  *(["--auto-split"] if split else []))
                        data = self.estimates(events)
                        self.assertEqual(len(data), 1)
                        self.assertTrue(data[0]["written_to_project"])
                        self.assertEqual(data[0]["camera_model"], "brown")
                        camera = self.export()[0]
                        self.assertEqual(camera["camera_model"], "brown")
                        self.assertEqual(camera["parameter_source"], "exif")
                        self.assertFalse(camera["allow_refinement"])
                        self.assertAlmostEqual(camera["fx"], data[0]["fx"])
                        self.assertNotAlmostEqual(camera["fx"], 120)
                        self.assertAlmostEqual(camera["cx"], 32)
                        self.assertAlmostEqual(camera["cy"], 32)
                        for key in ("k1", "k2", "k3", "k4", "p1", "p2", "theta_max",
                                    "fov_deg", "image_circle_radius"):
                            self.assertEqual(camera.get(key, 0), 0, key)

    def test_failed_reset_keeps_project(self):
        self.set_camera("brown")
        before = self.project.read_bytes()
        for image in self.images.iterdir():
            image.unlink()
        self.estimate("--reset-cameras", "--auto-split", ok=False)
        self.assertEqual(self.project.read_bytes(), before)

    def test_gui_switch_to_automatic_estimation(self):
        node = shutil.which("node")
        if not node:
            self.skipTest("node is not available")
        gui = Path(__file__).resolve().parents[2] / "sfm-gui" / "src" / "pipeline.js"
        work = self.root / "gui-work"
        script = r"""
const assert = require('assert');
const fs = require('fs');
const path = require('path');
const [gui, work, images, bin] = process.argv.slice(1);
const p = require(gui);
(async () => {
  p.setUserDataDir(path.join(work, '..', 'gui-profile'));
  await p.createProject({workDir: work, name: 'test', binDir: bin});
  let state = p.loadState(work);
  state.binDir = bin;
  p.saveState(state);
  await p.addFolder(p.loadState(work), images, {ext: '.png'});
  state = p.loadState(work);
  await p.setGroupCamera(state, state.groups[0].groupId, {
    fx: 120, fy: 125, cx: 30, cy: 33, k1: -0.1, k2: 0.02, k3: 0,
    p1: 0, p2: 0, cameraModel: 'opencv_fisheye', k4: 0, fixIntrinsics: true
  });
  state = await p.prepareImagesAll(p.loadState(work));
  let project = JSON.parse(fs.readFileSync(state.imagesAllPath, 'utf8'));
  assert.strictEqual(project.cameras[0].camera_model, 'opencv_fisheye');
  assert.strictEqual(project.cameras[0].fx, 120);

  const summary = await p.setProjectCameraAuto(p.loadState(work));
  assert.strictEqual(summary.cameraMode, 'auto');
  state = await p.prepareImagesAll(p.loadState(work));
  project = JSON.parse(fs.readFileSync(state.imagesAllPath, 'utf8'));
  const c = project.cameras[0];
  assert.strictEqual(c.camera_model, 'brown');
  assert.strictEqual(c.parameter_source, 'exif');
  assert.notStrictEqual(c.fx, 120);
  assert.strictEqual(c.k1, 0);

  // Stale CLI stages must not appear as completed in the GUI.
  fs.mkdirSync(path.join(work, 'feat'), {recursive: true});
  fs.writeFileSync(path.join(work, 'feat', '0.isat_feat'), '');
  fs.mkdirSync(path.join(work, 'geo'), {recursive: true});
  fs.writeFileSync(path.join(work, 'geo', 'pairs.json'), '{}');
  fs.mkdirSync(path.join(work, 'incremental_sfm'), {recursive: true});
  fs.writeFileSync(path.join(work, 'incremental_sfm', 'poses.json'), '{}');
  fs.writeFileSync(path.join(work, 'pipeline_stages.json'),
                   JSON.stringify({schema_version: 1,
                                   stale_steps: ['match', 'tracks', 'incremental_sfm']}));
  const status = p.loadPipelineStatus(work);
  assert.strictEqual(status.stages.features.status, 'done');
  assert.strictEqual(status.stages.matching.status, 'pending');
  assert.strictEqual(status.stages.sfm.status, 'pending');
  assert.strictEqual(p.getPipelinePlan(work).resumeFrom, 'matching');
})().catch(e => { console.error(e); process.exit(1); });
"""
        env = dict(os.environ, ISAT_BIN_DIR=str(BUILD))
        p = subprocess.run([node, "-e", script, str(gui), str(work), str(self.images),
                            str(BUILD)], text=True, env=env,
                           stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        self.assertEqual(p.returncode, 0, p.stdout + "\n" + p.stderr)

    def test_gui_continue_restarts_after_camera_change(self):
        node = shutil.which("node")
        if not node:
            self.skipTest("node is not available")
        sys.path.insert(0, str(Path(__file__).resolve().parent))
        import test_pipeline_strategy as pipeline_test

        gui = Path(__file__).resolve().parents[2] / "sfm-gui" / "src" / "pipeline.js"
        work = self.root / "gui-work"
        bins = self.root / "gui-bin"
        bins.mkdir()
        for tool in ("isat_project", "isat_camera_estimator"):
            (bins / tool).symlink_to(BUILD / tool)
        calls = self.root / "gui-calls.jsonl"
        wrapper = bins / "isat_sfm"
        wrapper.write_text(
            "#!" + sys.executable + "\n"
            "import json, os, sys\n"
            "args = sys.argv[1:]\n"
            "with open(" + repr(str(calls)) + ", 'a') as f:\n"
            "    f.write(json.dumps(args) + '\\n')\n"
            "if '--dry-run' in args:\n"
            "    os.execv(" + repr(str(BUILD / "isat_sfm")) + ", ['isat_sfm'] + args)\n")
        wrapper.chmod(0o755)

        env = dict(os.environ, ISAT_BIN_DIR=str(bins))
        prefix = r"""
const assert = require('assert');
const fs = require('fs');
const path = require('path');
const [gui, work, images, bin, scenario] = process.argv.slice(1);
const p = require(gui);
(async () => {
  p.setUserDataDir(path.join(work, '..', 'gui-profile'));
"""
        def run_node(body, scenario=""):
            script = prefix + body + "\n})().catch(e => { console.error(e); process.exit(1); });"
            result = subprocess.run(
                [node, "-e", script, str(gui), str(work), str(self.images), str(bins), scenario],
                text=True, env=env, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
            self.assertEqual(result.returncode, 0, result.stdout + "\n" + result.stderr)

        run_node(r"""
  await p.createProject({workDir: work, name: 'test', binDir: bin});
  await p.addFolder(p.loadState(work), images, {ext: '.png'});
  const state = p.loadState(work);
  await p.setGroupCamera(state, state.groups[0].groupId, {
    fx: 60, fy: 60, cx: 32, cy: 32, cameraModel: 'brown', fixIntrinsics: true
  });
  await p.prepareImagesAll(p.loadState(work));
""")

        initial = self.root / "initial-bin"
        initial.mkdir()
        shutil.copy2(BUILD / "isat_sfm", initial / "isat_sfm")
        for tool in pipeline_test.TOOLS:
            target = initial / tool
            target.write_text(pipeline_test.MOCK)
            target.chmod(0o755)
        initial_env = dict(os.environ, ISAT_MOCK_STATE=str(self.root / "mock-state.json"))
        result = subprocess.run(
            [str(initial / "isat_sfm"), "-w", str(work), "--existing-task",
             "--strategy", "calibrated", "--geometry-backend", "cpu",
             "--steps", "extract,match"],
            text=True, env=initial_env, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        self.assertEqual(result.returncode, 0, result.stdout + "\n" + result.stderr)

        body = r"""
  fs.writeFileSync(path.join(work, 'insightat-pipeline-status.json'), JSON.stringify({
    version: 1,
    stages: {features: {status: 'done'}, matching: {status: 'done'}, sfm: {status: 'pending'}}
  }));
  let state = p.loadState(work);
  if (scenario === 'change' || scenario === 'invalid') {
    await p.setGroupCamera(state, state.groups[0].groupId, {
      fx: 80, fy: 80, cx: 32, cy: 32, cameraModel: 'brown', fixIntrinsics: true
    });
  }
  if (scenario === 'invalid') {
    const config = path.join(work, 'pipeline_config.json');
    fs.writeFileSync(config, '{invalid');
    const before = fs.readFileSync(path.join(work, 'images_all.json'));
    await assert.rejects(p.runReconstruction(p.loadState(work), {mode: 'continue'}));
    assert(fs.existsSync(path.join(work, 'feat', '0.isat_feat')));
    assert(fs.existsSync(path.join(work, 'geo', 'pairs.json')));
    assert(fs.readFileSync(path.join(work, 'images_all.json')).equals(before));
  } else {
    await p.runReconstruction(p.loadState(work), {mode: 'continue'});
  }
"""
        def actual_runs():
            if not calls.exists():
                return []
            runs = [json.loads(line) for line in calls.read_text().splitlines()]
            return [r[r.index("--steps") + 1] for r in runs if "--dry-run" not in r]

        run_node(body, "unchanged")
        self.assertEqual(actual_runs(), ["tracks,seed_eval,incremental_sfm,undistort"])

        # Restore the partial pipeline because the mock continuation removed its outputs.
        (work / "geo").mkdir(exist_ok=True)
        (work / "geo" / "pairs.json").write_text("{}")
        calls.unlink()
        run_node(body, "change")
        self.assertEqual(actual_runs(),
                         ["extract,match,tracks,seed_eval,incremental_sfm,undistort"])

        (work / "feat").mkdir(exist_ok=True)
        (work / "feat" / "0.isat_feat").write_text("features")
        (work / "geo").mkdir(exist_ok=True)
        (work / "geo" / "pairs.json").write_text("{}")
        calls.unlink()
        run_node(body, "invalid")
        self.assertEqual(actual_runs(), [])


MOCK_SFM = r'''#!/usr/bin/env python3
import json, os, struct, sys
from pathlib import Path

args = sys.argv[1:]
out = Path(args[args.index("-o") + 1])
out.mkdir(parents=True, exist_ok=True)
(out / "poses.json").write_text(json.dumps({"poses": [{"image_index": i} for i in range(3)]}))
counts = {"strategy_00_balanced": (5, 9), "strategy_01_wide_baseline": (8, 3),
          "strategy_02_support_first": (2, 2), "strategy_03_conservative": (1, 1)}
colmap_count, bundle_count = counts[out.name]
mode = os.environ["ISAT_SEED_EXPORT"]
if mode in ("binary", "both", "text"):
    model = out / "colmap" / "sparse" / "0"
    model.mkdir(parents=True, exist_ok=True)
    if mode == "text":
        (model / "points3D.txt").write_text(
            "# 3D point list\n" + "".join(f"{i} 0 0 1 0 0 0 0\n" for i in range(colmap_count)))
    else:
        (model / "points3D.bin").write_bytes(struct.pack("<Q", colmap_count))
if mode in ("bundler", "both"):
    (out / "bundler").mkdir(exist_ok=True)
    (out / "bundler" / "bundle.out").write_text(f"# Bundle file v0.3\n3 {bundle_count}\n")
'''


class SeedEvaluationTest(Base):
    def evaluate(self, models, mode, *extra):
        project = self.root / "images_all.json"
        project.write_text(json.dumps({
            "cameras": [{"camera_model": m} for m in models],
            "images": [{"path": f"{i}.png", "camera_index": i % len(models)}
                       for i in range(3)]}))
        mock = self.root / "mock_sfm"
        mock.write_text(MOCK_SFM)
        mock.chmod(0o755)
        out = self.root / "out"
        shutil.rmtree(out, ignore_errors=True)
        env = dict(os.environ, ISAT_SEED_EXPORT=mode)
        p = subprocess.run(
            [str(BUILD / "isat_seed_eval"), "-t", str(self.root / "tracks"),
             "-p", str(project), "-m", str(self.root / "pairs.json"),
             "-g", str(self.root), "-o", str(out), "--incremental-sfm-bin", str(mock),
             *extra],
            cwd=self.root, env=env, text=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        self.assertEqual(p.returncode, 0, p.stdout + "\n" + p.stderr)
        report = json.loads((out / "report.json").read_text())
        counts = {r["strategy"]["name"]: r["metrics"]["triangulated_points"]
                  for r in report["results"]}
        best = json.loads((out / "best_seed.json").read_text())
        return counts, best

    def test_fisheye_and_mixed_count_colmap_points(self):
        for models in (["opencv_fisheye"], ["brown", "opencv_fisheye"]):
            for mode in ("binary", "text", "both"):
                with self.subTest(models=models, mode=mode):
                    counts, best = self.evaluate(models, mode)
                    self.assertEqual(counts, {"balanced": 5, "wide_baseline": 8,
                                              "support_first": 2, "conservative": 1})
                    self.assertEqual(best["best_strategy"]["name"], "wide_baseline")
                    self.assertEqual(best["metrics"]["triangulated_points"], 8)

    def test_calibrated_pinhole_and_fallbacks(self):
        counts, best = self.evaluate(["brown"], "binary", "--calibrated-tracks")
        self.assertEqual(counts["wide_baseline"], 8)
        self.assertEqual(best["best_strategy"]["name"], "wide_baseline")

        counts, best = self.evaluate(["opencv_fisheye"], "bundler")
        self.assertEqual(counts["balanced"], 9)
        self.assertEqual(best["best_strategy"]["name"], "balanced")

        counts, best = self.evaluate(["brown"], "bundler")
        self.assertEqual(counts["balanced"], 9)
        self.assertEqual(best["best_strategy"]["name"], "balanced")

        # Default pinhole evaluation retains its original Bundler count.
        counts, best = self.evaluate(["brown"], "both")
        self.assertEqual(counts["balanced"], 9)
        self.assertEqual(best["best_strategy"]["name"], "balanced")

        counts, best = self.evaluate(["brown"], "text")
        self.assertEqual(counts["wide_baseline"], 8)

        counts, _ = self.evaluate(["opencv_fisheye"], "none")
        self.assertEqual(set(counts.values()), {0})


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--build", required=True)
    args, rest = parser.parse_known_args()
    BUILD = Path(args.build).resolve()
    unittest.main(argv=[sys.argv[0]] + rest)
