#!/usr/bin/env python3
"""add-images must number files in a stable filename order."""

import argparse
import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

BUILD = Path()


class AddImagesOrderTest(unittest.TestCase):
    def run_tool(self, *args):
        p = subprocess.run([str(BUILD / "isat_project"), *[str(a) for a in args]],
                           text=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        self.assertEqual(p.returncode, 0, p.stdout + "\n" + p.stderr)
        return p

    def test_add_images_sorts_by_filename(self):
        with tempfile.TemporaryDirectory(prefix="isat-add-images-") as tmp:
            root = Path(tmp)
            images = root / "images"
            images.mkdir()
            for name in ("c.png", "a.png", "b.png"):
                (images / name).write_bytes(b"not-an-image")
            project = root / "project.iat"
            self.run_tool("create", "-p", project)
            p = self.run_tool("add-group", "-p", project, "-n", "g")
            events = [json.loads(line[len("ISAT_EVENT "):])
                      for line in p.stdout.splitlines() if line.startswith("ISAT_EVENT ")]
            group = next(e["data"]["group_id"] for e in events if "group_id" in e.get("data", {}))
            self.run_tool("add-images", "-p", project, "-g", group, "-i", images, "--ext", ".png")
            task_out = self.run_tool("create-at-task", "-p", project)
            task_events = [json.loads(line[len("ISAT_EVENT "):])
                           for line in task_out.stdout.splitlines()
                           if line.startswith("ISAT_EVENT ")]
            task = next(e["data"]["task_id"] for e in task_events
                        if "task_id" in e.get("data", {}))
            exported = root / "images_all.json"
            self.run_tool("extract", "-p", project, "-t", task, "-o", exported, "-a")
            names = [Path(im["path"]).name for im in json.loads(exported.read_text())["images"]]
            self.assertEqual(names, ["a.png", "b.png", "c.png"])


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--build", required=True)
    args, rest = parser.parse_known_args()
    BUILD = Path(args.build).resolve()
    unittest.main(argv=[sys.argv[0]] + rest)
