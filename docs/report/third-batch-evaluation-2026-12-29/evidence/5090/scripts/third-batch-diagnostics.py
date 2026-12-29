#!/usr/bin/env python3
"""Run post-hoc drone diagnostics without touching the product checkout."""

import importlib.util
import json
import pathlib
import subprocess
import sys
import threading
import time

import numpy as np


ROOT = pathlib.Path("/tmp/insightat-third-batch/5090")
AERIAL = pathlib.Path("/tmp/insightat-second-batch/aerial-pilot")
IMAGE_DIR = AERIAL / "input/images"
ISAT = pathlib.Path("/tmp/insightat-second-batch/aerial-pilot/build-c7bca9/isat_sfm")
EVALUATOR = AERIAL / "evaluate_checkpoints.py"
RANDOM_SEED = "42"


def load_evaluator():
    spec = importlib.util.spec_from_file_location("checkpoint_eval", EVALUATOR)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    original_distort = module.distort
    original_intrinsics = module.camera_intrinsics

    def distort(x, y, camera):
        if camera["model"] != "FULL_OPENCV":
            return original_distort(x, y, camera)
        p = camera["params"]
        k1, k2, p1, p2, k3, k4, k5, k6 = p[4:12]
        r2 = x * x + y * y
        r4 = r2 * r2
        r6 = r4 * r2
        denominator = 1 + k4 * r2 + k5 * r4 + k6 * r6
        radial = (1 + k1 * r2 + k2 * r4 + k3 * r6) / denominator
        return (
            x * radial + 2 * p1 * x * y + p2 * (r2 + 2 * x * x),
            y * radial + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y,
        )

    def camera_intrinsics(camera):
        if camera["model"] == "FULL_OPENCV":
            return tuple(camera["params"][:4])
        return original_intrinsics(camera)

    module.distort = distort
    module.camera_intrinsics = camera_intrinsics
    return module


def sample_gpu(proc, output):
    with output.open("w") as stream:
        stream.write("elapsed_s,memory_used_mib,utilization_percent\n")
        start = time.monotonic()
        while proc.poll() is None:
            row = subprocess.run(
                [
                    "nvidia-smi",
                    "--query-gpu=memory.used,utilization.gpu",
                    "--format=csv,noheader,nounits",
                ],
                capture_output=True,
                text=True,
                check=False,
            )
            if row.returncode == 0 and row.stdout.strip():
                values = row.stdout.strip().split(",", 1)
                stream.write(
                    f"{time.monotonic()-start:.3f},{values[0].strip()},"
                    f"{values[1].strip() if len(values) > 1 else ''}\n"
                )
                stream.flush()
            time.sleep(1)


def evaluate(work_dir):
    evaluator = load_evaluator()
    evaluator.ROOT = work_dir
    evaluator.MODEL = work_dir / "incremental_sfm/colmap/sparse/0"
    evaluator.OBS_FILE = AERIAL / "input/gcp/gcp_obs.csv"
    evaluator.COORD_FILE = AERIAL / "input/gcp/GCP_MN95.txt"
    evaluator.MANIFEST_FILE = AERIAL / "input/MANIFEST.json"
    evaluator.main()


def run_variant(name, options, camera=None):
    work_dir = ROOT / "drone-diagnostics" / name
    work_dir.mkdir(parents=True, exist_ok=True)
    command = [
        str(ISAT),
        "-i",
        str(IMAGE_DIR),
        "-w",
        str(work_dir),
        "--refine",
        "on",
        "--random-seed",
        RANDOM_SEED,
        *options,
    ]
    if camera:
        camera_path = work_dir / "camera.json"
        camera_path.write_text(json.dumps(camera, indent=2) + "\n")
        command.extend(["--camera", str(camera_path)])
    (work_dir / "command.txt").write_text(" ".join(command) + "\n")
    wrapped = ["/usr/bin/time", "-v", "-o", str(work_dir / "time-v.txt"), *command]
    with (work_dir / "stdout.log").open("w") as stdout, (
        work_dir / "stderr.log"
    ).open("w") as stderr:
        proc = subprocess.Popen(wrapped, stdout=stdout, stderr=stderr)
        sampler = threading.Thread(
            target=sample_gpu,
            args=(proc, work_dir / "gpu-samples.csv"),
            daemon=True,
        )
        sampler.start()
        code = proc.wait()
        sampler.join()
    (work_dir / "run.exit").write_text(f"{code}\n")
    if code == 0:
        evaluate(work_dir)
        model = load_evaluator()
        model_path = work_dir / "incremental_sfm/colmap/sparse/0"
        cameras = model.read_cameras(model_path / "cameras.bin")
        result = json.loads((work_dir / "checkpoint-evaluation.json").read_text())
        summary = result["holdout_summary_m"]
        row = {
            "variant": name,
            "exit_code": code,
            "registered_images": result["registered_images"],
            "camera_parameters": {
                str(k): {"model": v["model"], "params": list(v["params"])}
                for k, v in cameras.items()
            },
            "holdout_summary_m": summary,
            "command": command,
        }
        work_dir.joinpath("summary.json").write_text(
            json.dumps(row, indent=2) + "\n"
        )
        print(json.dumps(row), flush=True)
    else:
        print(json.dumps({"variant": name, "exit_code": code}), flush=True)
    return code


def main():
    base = 4256.000521891982
    camera_template = {
        "schema_version": 1,
        "cameras": [
            {
                "camera_model": "brown",
                "width": 5472,
                "height": 3648,
                "fx": base,
                "fy": base,
                "cx": 2736,
                "cy": 1824,
                "distortion": {"k1": 0, "k2": 0, "k3": 0, "p1": 0, "p2": 0},
                "intrinsics_mode": "refine",
            }
        ],
    }
    variants = [
        ("all_intrinsics_fixed", ["--fix-intrinsics", "--image-max-dim", "3200"], None),
        ("full_resolution", ["--image-max-dim", "6000"], None),
        (
            "focal_initial_90pct",
            ["--image-max-dim", "3200"],
            {**camera_template, "cameras": [{**camera_template["cameras"][0],
                "fx": base * 0.9, "fy": base * 0.9}]},
        ),
        (
            "focal_initial_110pct",
            ["--image-max-dim", "3200"],
            {**camera_template, "cameras": [{**camera_template["cameras"][0],
                "fx": base * 1.1, "fy": base * 1.1}]},
        ),
    ]
    requested = set(sys.argv[1:])
    if requested:
        variants = [variant for variant in variants if variant[0] in requested]
        if len(variants) != len(requested):
            raise SystemExit(f"Unknown or duplicate diagnostic variants: {requested}")
    rows = []
    for name, options, camera in variants:
        print(f"START {name}", flush=True)
        code = run_variant(name, options, camera)
        rows.append({"variant": name, "exit_code": code})
        if code != 0:
            break
    (ROOT / "drone-diagnostics" / "runs.json").write_text(
        json.dumps(rows, indent=2) + "\n"
    )


if __name__ == "__main__":
    main()
