"""Decode a calibrated video into an ordered isat_sfm --video directory.

Display rotation metadata is ignored. Calibrate against the stored pixel orientation.
"""
import argparse
import json
import shutil
import subprocess
import sys
import tempfile
from fractions import Fraction
from pathlib import Path


def decode(source, target, calibration, *, relative_ns=False):
    if target.exists():
        raise ValueError(f"output already exists: {target}")
    for tool in ("ffprobe", "ffmpeg"):
        if not shutil.which(tool):
            raise ValueError(f"{tool} missing from PATH, install FFmpeg or use a frame directory")
    camera, = json.loads(calibration.read_text(encoding="utf-8"))["cameras"]
    info = json.loads(subprocess.check_output([
        "ffprobe", "-loglevel", "error", "-select_streams", "v:0",
        "-show_entries", "stream=time_base:frame=best_effort_timestamp,width,height",
        "-of", "json", str(source.resolve())]))
    time_base = Fraction(info["streams"][0]["time_base"])
    frames = []
    for i, frame in enumerate(info["frames"]):
        if any(frame[k] != camera[k] for k in ("width", "height")):
            raise ValueError(f"frame {i} stored resolution differs from calibration "
                             "(display rotation ignored)")
        pts = int(frame["best_effort_timestamp"])
        if i == 0:
            first_pts = pts
        timestamp = float(pts * time_base)
        if frames and timestamp <= frames[-1]["timestamp"]:
            raise ValueError(f"non-increasing presentation time at frame {i}")
        frames.append(dict(frame=i, path=f"{i:09d}.png", timestamp=timestamp, segment=0))
        if relative_ns:
            frames[-1]["relative_ns"] = round((pts - first_pts) * time_base * 1_000_000_000)
    if len(frames) < 2:
        raise ValueError("expected at least two video frames")
    target.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=target.parent) as temp:
        directory = Path(temp) / "frames"
        directory.mkdir()
        subprocess.run(["ffmpeg", "-nostdin", "-loglevel", "error", "-xerror", "-noautorotate",
                        "-i", str(source.resolve()), "-map", "0:v:0", "-fps_mode", "passthrough",
                        "-start_number", "0", "%09d.png"], cwd=directory, check=True)
        if {p.name for p in directory.glob("*.png")} != {f["path"] for f in frames}:
            raise ValueError("decoded frames do not agree with ffprobe timestamps")
        (directory / "frames.json").write_text(json.dumps(dict(schema_version=1, frames=frames)))
        directory.rename(target)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("target", type=Path)
    parser.add_argument("--camera", required=True, type=Path)
    args = parser.parse_args()
    print("Use fixed zoom and disabled stabilization. Display rotation is ignored.",
          file=sys.stderr)
    try:
        decode(args.source, args.target, args.camera)
    except (OSError, ValueError, KeyError, IndexError, subprocess.CalledProcessError) as exc:
        parser.error(str(exc))
