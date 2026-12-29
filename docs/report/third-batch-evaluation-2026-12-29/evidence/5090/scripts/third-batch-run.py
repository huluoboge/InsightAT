#!/usr/bin/env python3
"""Run third-batch controlled SfM trials serially with resource monitoring."""

import hashlib
import json
import os
import pathlib
import shutil
import subprocess
import threading
import time

import psutil


ROOT = pathlib.Path("/tmp/insightat-third-batch/5090")
DATA = ROOT / "data"
OUT = ROOT / "runs"
ISAT = pathlib.Path("/tmp/insightat-second-batch/aerial-pilot/build-c7bca9/isat_sfm")
EVALUATOR = pathlib.Path("/tmp/insightat-third-batch-evaluate.py")
SOURCE_SHA = subprocess.check_output(
    ["git", "-C", "/home/jones/Git/01jones/insight-at/main/InsightAT",
     "rev-parse", "HEAD"], text=True
).strip()


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def run_capture(name, image_dir, options, evaluation=None, camera=None):
    work = OUT / name
    if work.exists() and any(work.iterdir()):
        raise RuntimeError(f"Refusing to overwrite existing run directory: {work}")
    work.mkdir(parents=True, exist_ok=True)
    camera_path = None
    if camera is not None:
        camera_path = work / "camera.json"
        camera_path.write_text(json.dumps(camera, indent=2) + "\n")
    command = [
        str(ISAT), "-i", str(image_dir), "-w", str(work),
        "--random-seed", "42", *options,
    ]
    if camera_path:
        command.extend(["--camera", str(camera_path)])
    (work / "command.txt").write_text(json.dumps(command, indent=2) + "\n")
    audit_paths = sorted(path for path in image_dir.rglob("*") if path.is_file())
    image_paths = sorted(path for path in audit_paths
                         if path.suffix.lower() in {".jpg", ".jpeg", ".png", ".tif", ".tiff"})
    image_hashes = [
        {
            "relative_path": str(path.relative_to(image_dir)),
            "bytes": path.stat().st_size,
            "sha256": sha256(path),
        }
        for path in image_paths
    ]
    manifest_hash = hashlib.sha256(
        "\n".join(f"{row['relative_path']} {row['sha256']}" for row in image_hashes).encode()
    ).hexdigest()
    (work / "image-manifest.json").write_text(json.dumps({
        "image_count": len(image_hashes),
        "manifest_sha256": manifest_hash,
        "images": image_hashes,
    }, indent=2) + "\n")
    (work / "source.json").write_text(json.dumps({
        "source_commit": SOURCE_SHA,
        "source_branch": "feature/pinhole",
        "input_directory": str(image_dir),
        "registered_candidate_image_count": len(image_hashes),
        "command": command,
        "camera_json": camera,
        "strategy_note": (
            "camera JSON selects InsightAT calibrated strategy; supplied intrinsics_mode=fixed"
            if camera is not None else "InsightAT default strategy; no camera JSON supplied"
        ),
    }, indent=2) + "\n")
    available_gib = psutil.virtual_memory().available / 2**30
    free_disk_gib = shutil.disk_usage("/tmp").free / 2**30
    if available_gib < 8 or free_disk_gib < 35:
        raise RuntimeError(
            f"Resource guard refused to start {name}: available RAM={available_gib:.1f} GiB, "
            f"/tmp free={free_disk_gib:.1f} GiB"
        )
    env = os.environ.copy()
    env["CUDA_VISIBLE_DEVICES"] = "0"
    wrapped = ["/usr/bin/time", "-v", "-o", str(work / "time-v.txt"), *command]
    samples_path = work / "resource-samples.csv"
    proc = subprocess.Popen(
        wrapped, stdout=(work / "stdout.log").open("w"),
        stderr=(work / "stderr.log").open("w"), env=env,
    )
    start = time.monotonic()
    peak_rss = 0
    peak_gpu_mib = 0
    abort_reason = None
    with samples_path.open("w") as samples:
        samples.write("elapsed_s,available_ram_gib,process_rss_mib,gpu_used_mib,gpu_util_percent\n")
        while proc.poll() is None:
            rss = 0
            try:
                root_proc = psutil.Process(proc.pid)
                rss = root_proc.memory_info().rss
                for child in root_proc.children(recursive=True):
                    try:
                        rss += child.memory_info().rss
                    except psutil.Error:
                        pass
            except psutil.Error:
                pass
            peak_rss = max(peak_rss, rss)
            gpu = subprocess.run(
                ["nvidia-smi", "--query-gpu=memory.used,utilization.gpu",
                 "--format=csv,noheader,nounits"],
                capture_output=True, text=True, check=False,
            )
            gpu_used, gpu_util = "", ""
            if gpu.returncode == 0 and gpu.stdout.strip():
                values = gpu.stdout.strip().split(",", 1)
                gpu_used = int(values[0].strip())
                gpu_util = values[1].strip() if len(values) > 1 else ""
                peak_gpu_mib = max(peak_gpu_mib, gpu_used)
            available_gib = psutil.virtual_memory().available / 2**30
            samples.write(
                f"{time.monotonic()-start:.3f},{available_gib:.2f},"
                f"{rss/2**20:.1f},{gpu_used},{gpu_util}\n"
            )
            samples.flush()
            if rss > 14 * 2**30:
                abort_reason = f"process-tree RSS exceeded 14 GiB ({rss/2**30:.1f} GiB)"
                try:
                    for child in psutil.Process(proc.pid).children(recursive=True):
                        child.terminate()
                except psutil.Error:
                    pass
                proc.terminate()
                break
            if available_gib < 5:
                abort_reason = f"system available RAM fell below 5 GiB ({available_gib:.1f} GiB)"
                try:
                    for child in psutil.Process(proc.pid).children(recursive=True):
                        child.terminate()
                except psutil.Error:
                    pass
                proc.terminate()
                break
            time.sleep(1)
    if abort_reason:
        try:
            proc.wait(timeout=20)
        except subprocess.TimeoutExpired:
            proc.kill()
    code = proc.wait()
    (work / "run.exit").write_text(f"{code}\n")
    (work / "resource-peak.json").write_text(json.dumps({
        "peak_sampled_process_tree_rss_bytes": peak_rss,
        "peak_sampled_process_tree_rss_gib": peak_rss / 2**30,
        "peak_sampled_gpu_used_mib": peak_gpu_mib,
        "abort_reason": abort_reason,
    }, indent=2) + "\n")
    if code == 0 and evaluation is not None:
        eval_command = [
            "python", str(EVALUATOR), "--kind", evaluation["kind"],
            "--audit", str(evaluation["audit"]),
            "--model", str(work / "incremental_sfm/colmap/sparse/0"),
            "--output", str(work / evaluation["output"]),
        ]
        if "scan" in evaluation:
            eval_command.extend(["--scan", evaluation["scan"]])
        (work / "evaluation-command.txt").write_text(
            json.dumps(eval_command, indent=2) + "\n"
        )
        evaluation_proc = subprocess.run(
            eval_command, stdout=(work / "evaluation.log").open("w"),
            stderr=subprocess.STDOUT, text=True, check=False,
        )
        (work / "evaluation.exit").write_text(f"{evaluation_proc.returncode}\n")
        if evaluation_proc.returncode != 0:
            raise RuntimeError(f"Evaluation failed for {name}: {evaluation_proc.returncode}")
    summary = {
        "name": name,
        "exit_code": code,
        "abort_reason": abort_reason,
        "registered_images": None,
        "input_image_count": len(image_hashes),
        "image_manifest_sha256": manifest_hash,
        "source_commit": SOURCE_SHA,
        "command": command,
        "peak_sampled_process_tree_rss_gib": peak_rss / 2**30,
        "peak_sampled_gpu_used_mib": peak_gpu_mib,
        "evaluation": evaluation["output"] if evaluation else None,
    }
    timing_path = work / "sfm_timing.json"
    if timing_path.exists():
        timing = json.loads(timing_path.read_text())
        summary["pipeline_elapsed_s"] = timing.get("total_s")
        summary["stage_timings"] = timing.get("steps")
    if evaluation and (work / evaluation["output"]).is_file():
        evaluation_data = json.loads((work / evaluation["output"]).read_text())
        summary["registered_images"] = evaluation_data.get("registered_images")
        summary["holdout_summary_m"] = evaluation_data.get(
            "holdout_summary_m",
            evaluation_data.get("holdout_position_summary"),
        )
    (work / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps(summary), flush=True)
    return code


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    args = __import__("sys").argv[1:]
    if not args:
        raise SystemExit("Pass one or more run names to execute")
    heig_audit = ROOT / "inputs/yverdon-evaluation-input.json"
    dtu_audit = ROOT / "inputs/dtu-input-audit.json"
    specs = {
        "yverdon_default": (
            DATA / "heig-p4rtk-yverdon/images/100_0045",
            ["--image-max-dim", "6000"],
            {"kind": "surveyed", "audit": heig_audit, "output": "checkpoint-evaluation.json"},
            None,
        ),
        "vault_default": (
            DATA / "heig-banc-stereo-voute/images",
            ["--image-max-dim", "3200"],
            None,
            None,
        ),
    }
    for scan in ("scan1", "scan6"):
        image_dir = DATA / "dtu-sampleset/MVS Data/Rectified" / scan
        known_camera = json.loads((ROOT / "inputs" / f"{scan}-camera.json").read_text())
        for mode, camera in (("default", None), ("known_intrinsics", known_camera)):
            name = f"dtu_{scan}_{mode}"
            evaluation = {
                "kind": "dtu", "audit": dtu_audit,
                "scan": scan, "output": "pose-evaluation.json",
            }
            specs[name] = (
                image_dir,
                ["--image-max-dim", "3200"],
                evaluation,
                camera,
            )
    for name in args:
        if name not in specs:
            raise SystemExit(f"Unknown run: {name}")
        image_dir, options, evaluation, camera = specs[name]
        code = run_capture(name, image_dir, options, evaluation, camera)
        if code != 0:
            raise SystemExit(code)


if __name__ == "__main__":
    main()
