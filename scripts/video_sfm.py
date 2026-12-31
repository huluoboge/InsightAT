"""Run calibrated video SfM with optical-flow keyframes and frame-by-frame PnP."""
import argparse
import json
import math
from pathlib import Path
import subprocess
import sys
import time

import cv2

from decode_video import decode
from video_flow import Camera, compact, select, timeline
from video_poses import localize, suggested_ranges, validate_map


def save(path, data):
    temp = path.with_suffix(".tmp")
    temp.write_text(json.dumps(data, allow_nan=False, indent=2) + "\n", encoding="utf-8")
    temp.replace(path)


def finish(work, metrics, poses, started):
    video = work / "video"
    result = json.loads((work / "result.json").read_text())
    metrics["run_id"] = result["run_id"]
    metrics["registered"] = len(json.loads(
        (work / "incremental_sfm/poses.json").read_text())["poses"])
    metrics["status"] = "complete" if metrics["registered"] == metrics["keyframes"] else "partial"
    if poses is not None:
        save(video / "poses.json", dict(schema_version=1, run_id=result["run_id"], frames=poses))
        metrics.update(solved=sum(f["status"] == "solved" for f in poses),
                       pnp=sum(f["source"] == "pnp" for f in poses))
        gap = longest = 0
        for frame in poses:
            gap = 0 if frame["status"] == "solved" else gap + 1
            longest = max(gap, longest)
        metrics["longest_gap"] = longest
        metrics["status"] = "partial" if longest else "complete"
    metrics["total_s"] = time.perf_counter()-started
    save(video / "summary.json", metrics)
    print("ISAT_EVENT " + json.dumps(dict(type="video.complete", ok=True, data=metrics)))


def check_anchors(work, camera):
    bundle = json.loads((work / "incremental_sfm/poses.json").read_text())
    try:
        validate_map(bundle["poses"])
    except ValueError as error:
        video = work / "video"
        frames = json.loads((video / "frames.json").read_text())["frames"]
        result = json.loads((work / "result.json").read_text())
        report = dict(run_id=result["run_id"], status="rejected", error=str(error),
                      input_frames=len(frames), registered=len(bundle["poses"]))
        save(video / "summary.json", report)
        ranges = suggested_ranges(work, frames, bundle["poses"], camera)
        selection = video / "selection.json"
        offset = json.loads(selection.read_text()).get("offset", 0) if selection.exists() else 0
        report["suggested_ranges"] = [[a+offset, b+offset] for a, b in ranges]
        save(video / "summary.json", report)
        print("ISAT_EVENT " + json.dumps(dict(type="video.complete", ok=False, data=report)))
        raise


def replay(work, started):
    config = json.loads((work / "pipeline_config.json").read_text())
    result = json.loads((work / "result.json").read_text())
    if "video" not in config or result["status"] != "completed" or "poses" not in result["artifacts"]:
        raise ValueError("Need a completed keyframe reconstruction")
    frames = json.loads((work / "video/frames.json").read_text())["frames"]
    if any(f["segment"] != 0 or f["status"] == "missing" for f in frames):
        raise ValueError("Localization requires one complete sequence")
    camera = Camera(config["effective_camera_document"])
    check_anchors(work, camera)
    poses = localize(Path(config["input"]), work, frames, camera)
    metrics = dict(input_frames=len(frames), keyframes=config["image_count"],
                   localization_s=time.perf_counter()-started, localization_only=True)
    finish(work, metrics, poses, started)


def run(args):
    start = time.perf_counter()
    cv2.setNumThreads(4)
    cv2.setRNGSeed(42)
    if args.localize_only:
        if args.source or args.camera or args.keyframes_only or args.frame_range:
            raise ValueError("Use --localize-only with -w and no new input")
        return replay(args.work.resolve(), start)
    if not args.source or not args.camera:
        raise ValueError("Provide a source and --camera")
    camera = Camera(args.camera)
    directory = args.source.resolve()
    work = args.work.resolve()
    if directory.is_file() and args.time_unit != "manifest":
        raise ValueError("File input uses the original video timestamps")
    if not directory.exists() or not args.sfm.is_file():
        raise ValueError("Input or isat_sfm executable missing")
    if work == directory or directory in work.parents:
        raise ValueError("Choose a work directory outside the input")
    if args.budget < 2:
        raise ValueError("Expected at least two keyframes")
    if not math.isfinite(args.parallax) or args.parallax <= 0:
        raise ValueError("Expected a positive angular threshold")
    if work.exists() and any(work.iterdir()):
        raise ValueError("Use a new work directory to keep each reconstruction separate")
    video = work / "video"
    video.mkdir(parents=True, exist_ok=True)
    if directory.is_file():
        decode(directory, video / "decoded", args.camera)
        directory = video / "decoded"
    frames = timeline(directory, args.time_unit)
    first, stop = args.frame_range or (0, len(frames))
    if not 0 <= first < stop <= len(frames) or stop-first < 2:
        raise ValueError("Frame range must contain at least two frames within the input")
    frames = frames[first:stop]
    decoded = time.perf_counter()
    select(directory, frames, camera, args.parallax)
    compact(frames, args.budget)
    manifest = video / "selection.json"
    save(manifest, dict(schema_version=1, offset=first, threshold_deg=args.parallax,
                        budget=args.budget, frames=frames))
    count = sum(f["keyframe"] for f in frames)
    print(f"{count}/{len(frames)} keyframes", file=sys.stderr, flush=True)
    selected = time.perf_counter()
    command = [str(args.sfm.resolve()), "--video", str(directory), "--video-manifest",
               str(manifest), "--camera", str(args.camera.resolve()), "-w", str(work),
               "--geometry-backend", args.geometry_backend, "--video-pairing", args.pairing]
    subprocess.run(command, check=True)
    check_anchors(work, camera)
    reconstructed = time.perf_counter()
    metrics = dict(input_frames=len(frames), keyframes=count, decode_s=decoded-start,
                   selection_s=selected-decoded, sfm_s=reconstructed-selected, command=command)
    poses = None
    if not args.keyframes_only:
        poses = localize(directory, work, frames, camera)
        metrics["localization_s"] = time.perf_counter()-reconstructed
    finish(work, metrics, poses, start)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path, nargs="?",
                        help="Video or flat frame directory. Calibrate in stored pixel orientation. "
                             "Display rotation is ignored.")
    parser.add_argument("--camera", type=Path)
    parser.add_argument("-w", "--work", required=True, type=Path)
    parser.add_argument("--sfm", type=Path, default=Path(__file__).resolve().parents[1]/"build/isat_sfm")
    parser.add_argument("--time-unit", choices=["manifest", "ns", "s"], default="manifest",
                        help="Use frames.json or read numeric filenames in ns or seconds")
    parser.add_argument("--frame-range", nargs=2, type=int, metavar=("START", "STOP"),
                        help="Reconstruct a separate clip by zero-based input offsets, stop exclusive")
    parser.add_argument("--budget", type=int, default=200, help="Soft keyframe budget")
    parser.add_argument("--parallax", type=float, default=1.25, help="Residual angle in degrees")
    parser.add_argument("--pairing", choices=["temporal", "retrieval"], default="temporal")
    parser.add_argument("--geometry-backend", choices=["auto", "cpu", "bearing-cuda"], default="auto")
    parser.add_argument("--localize-only", action="store_true",
                        help="Reuse the fixed map in -w, replacing only video poses and summary")
    parser.add_argument("--keyframes-only", action="store_true")
    try:
        run(parser.parse_args())
    except (ValueError, KeyError, OSError, subprocess.CalledProcessError, cv2.error) as error:
        parser.error(str(error))
