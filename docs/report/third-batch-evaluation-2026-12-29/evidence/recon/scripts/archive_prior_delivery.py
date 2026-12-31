#!/usr/bin/env python3
"""Preserve the already validated second-batch delivery_area baseline evidence."""

from __future__ import annotations

import shutil
from pathlib import Path


SOURCE = Path("/tmp/insightat-second-batch/eth3d-expansion")
DEST = Path(
    "/run/user/1000/cursor_agent_stores/"
    "bc-15321764-1267-47d4-b5f9-05db552b423c/files/internal/"
    "third-batch/recon/runs/delivery_area-r2"
)


def main() -> None:
    if DEST.exists():
        raise FileExistsError(f"Refusing to overwrite {DEST}")
    DEST.mkdir(parents=True)
    for relative in (
        "runs/delivery_area-r2/runner-delivery_area.log",
        "runs/delivery_area-r2/resource-summary-delivery_area.json",
        "runs/delivery_area-r2/resource-usage-delivery_area.csv",
        "runs/delivery_area-r2/artifacts/run.json",
        "runs/delivery_area-r2/artifacts/poses.json",
        "runs/delivery_area-r2/artifacts/estimated-poses.json",
        "runs/delivery_area-r2/artifacts/images_all.json",
        "runs/delivery_area-r2/artifacts/isat_sfm.log",
        "runs/delivery_area-r2/artifacts/sfm_timing.json",
        "delivery_area-r2/evaluation/pose_evaluation.json",
        "delivery_area-r2/evaluation/pose_evaluation.csv",
        "delivery_area-r2/evaluation/pose_comparison.csv",
        "delivery_area-r2/evaluation/ground_truth_poses.csv",
        "delivery_area-r2/evaluation/estimated_poses.csv",
    ):
        source = SOURCE / relative
        if not source.is_file():
            raise FileNotFoundError(source)
        destination = DEST / Path(relative).name
        if "evaluation/" in relative:
            destination = DEST / "evaluation" / Path(relative).name
        elif "/artifacts/" in relative:
            destination = DEST / "artifacts" / Path(relative).name
        destination.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(source, destination)
    (DEST / "baseline-source.txt").write_text(
        "Reused from the successful second-batch run; not rerun here.\n"
        "Target source SHA: c7bca9551874232a951e2cb53ea6622351e4e3fe.\n"
        "The current 89fb31ef03fc309cff9bab7780ae42b0fcde09d8 branch differs "
        "from that source revision only in documentation; current `src/` is "
        "identical and the four checked binaries have matching SHA-256.\n"
        f"Original evidence directory: {SOURCE}/runs/delivery_area-r2 and "
        f"{SOURCE}/delivery_area-r2/evaluation.\n",
        encoding="utf-8",
    )
    print(DEST)


if __name__ == "__main__":
    main()
