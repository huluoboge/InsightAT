#!/usr/bin/env python3
"""Copy only per-run stage logs into the evidence tree (never feature caches)."""

from __future__ import annotations

import json
import shutil
from pathlib import Path


ROOT = Path(
    "/run/user/1000/cursor_agent_stores/"
    "bc-15321764-1267-47d4-b5f9-05db552b423c/files/internal/"
    "third-batch/recon"
)
OUTPUT_ROOT = Path(
    "/home/recon/data/eth3d-prj/feature-pinhole-89fb31ef-third-batch"
)
BASELINE_ROOT = Path(
    "/home/recon/data/eth3d-prj/feature-pinhole-c7bca955-second-batch"
)


def main() -> None:
    status_path = ROOT / "run-status.json"
    if status_path.is_file():
        runs = json.loads(status_path.read_text(encoding="utf-8"))
        run_dirs = [f"{item['scene']}-{item['run_id']}" for item in runs]
        run_dirs.append("delivery_area-r2")
    else:
        run_dirs = [
            path.name
            for path in OUTPUT_ROOT.iterdir()
            if path.is_dir() and "-r" in path.name
        ]
    for run_name in run_dirs:
        scene, run_id = run_name.rsplit("-", 1)
        output_root = BASELINE_ROOT if run_name == "delivery_area-r2" else OUTPUT_ROOT
        source = output_root / run_name / "prj" / scene / "work" / "logs"
        destination = ROOT / "runs" / run_name / "artifacts" / "stage-logs"
        if source.is_dir():
            shutil.copytree(source, destination, dirs_exist_ok=True)
            print(f"ARCHIVED {run_name}: {source}")
        else:
            print(f"NO_STAGE_LOGS {run_name}")


if __name__ == "__main__":
    main()
