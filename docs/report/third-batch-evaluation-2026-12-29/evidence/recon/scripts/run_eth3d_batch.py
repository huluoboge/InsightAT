#!/usr/bin/env python3
"""Serial full-SfM runner with per-run resource guard and anomaly retries."""

from __future__ import annotations

import json
import os
import subprocess
import sys
from pathlib import Path
from typing import Any


REPO = Path("/home/recon/Git/04jones/InsightAT")
DATA = Path("/home/recon/vrdata2/000_open_datasets/ETH3D/wai_eth3d")
OUT_ROOT = Path(
    "/home/recon/data/eth3d-prj/feature-pinhole-89fb31ef-third-batch"
)
STORE = Path(
    "/run/user/1000/cursor_agent_stores/"
    "bc-15321764-1267-47d4-b5f9-05db552b423c/files/internal/"
    "third-batch/recon"
)
GUARD = STORE / "scripts" / "run_with_resource_guard.py"
EVALUATOR = REPO / "benchmarks/eth3d/evaluate_wai_eth3d_poses.py"
TARGET_COMMIT = "89fb31ef03fc309cff9bab7780ae42b0fcde09d8"

SCENE_COUNTS = {
    "courtyard": 38,
    "delivery_area": 44,
    "electro": 45,
    "facade": 76,
    "kicker": 31,
    "meadow": 15,
    "office": 26,
    "pipes": 14,
    "playground": 38,
    "relief": 31,
    "relief_2": 31,
    "terrace": 23,
    "terrains": 42,
}
NEW_SCENES = [
    "courtyard",
    "electro",
    "facade",
    "kicker",
    "meadow",
    "office",
    "pipes",
    "playground",
    "relief",
    "relief_2",
    "terrace",
]


def read_json(path: Path) -> dict[str, Any]:
    return json.loads(path.read_text(encoding="utf-8"))


def validate_run(scene: str, run_id: str) -> tuple[bool, dict[str, Any]]:
    output = OUT_ROOT / f"{scene}-{run_id}"
    project = output / "prj" / scene
    result_dir = STORE / "runs" / f"{scene}-{run_id}"
    run_path = project / "run.json"
    poses_path = project / "poses.json"
    issues: list[str] = []
    run: dict[str, Any] = {}
    evaluation: dict[str, Any] = {}

    if not run_path.is_file():
        issues.append("missing run.json")
    else:
        run = read_json(run_path)
        if run.get("exit_code") != 0:
            issues.append(f"run exit_code={run.get('exit_code')}")
        outputs = run.get("outputs", {})
        if not outputs.get("colmap_binary_complete"):
            issues.append("incomplete COLMAP sparse binary model")
        if outputs.get("undistorted_image_count") != SCENE_COUNTS[scene]:
            issues.append(
                f"undistorted image count={outputs.get('undistorted_image_count')}"
            )

    if not poses_path.is_file():
        issues.append("missing poses.json")
    else:
        poses = read_json(poses_path)
        matching = poses.get("matching", {})
        if matching.get("ground_truth_count") != SCENE_COUNTS[scene]:
            issues.append("ground-truth pose count mismatch")
        if matching.get("common_image_count") != SCENE_COUNTS[scene]:
            issues.append(
                f"registered/common poses={matching.get('common_image_count')}/"
                f"{SCENE_COUNTS[scene]}"
            )
        evaluation_path = result_dir / "evaluation" / "pose_evaluation.json"
        if evaluation_path.is_file():
            evaluation = read_json(evaluation_path)
            rows = evaluation.get("scenes", [])
            row = next((item for item in rows if item.get("scene") == scene), {})
            if not row.get("ok"):
                issues.append(f"pose evaluation not ok: {row.get('error', '')}")
            else:
                pos = row.get("position_rmse_m")
                rot = row.get("rotation_rmse_deg")
                if not isinstance(pos, (int, float)) or not isinstance(rot, (int, float)):
                    issues.append("missing/non-numeric pose metrics")
                elif pos > 1.0 or rot > 10.0:
                    issues.append(
                        f"gross external-reference deviation pos={pos}m rot={rot}deg"
                    )
        else:
            issues.append("missing pose_evaluation.json")

    status = {
        "scene": scene,
        "run_id": run_id,
        "complete": not issues,
        "issues": issues,
        "run_exit_code": run.get("exit_code"),
        "registered": (
            read_json(poses_path).get("matching", {}).get("common_image_count")
            if poses_path.is_file()
            else None
        ),
        "expected": SCENE_COUNTS[scene],
        "external_reference_metrics": (
            evaluation.get("scenes", [{}])[0]
            if evaluation.get("scenes")
            else None
        ),
    }
    (result_dir / "run-validation.json").write_text(
        json.dumps(status, indent=2, ensure_ascii=False) + "\n", encoding="utf-8"
    )
    return not issues, status


def run_one(scene: str, run_id: str) -> tuple[bool, dict[str, Any]]:
    output = OUT_ROOT / f"{scene}-{run_id}"
    result_dir = STORE / "runs" / f"{scene}-{run_id}"
    if output.exists() or result_dir.exists():
        raise FileExistsError(f"Refusing to overwrite existing run: {scene}-{run_id}")
    output.mkdir(parents=True, exist_ok=False)
    result_dir.mkdir(parents=True, exist_ok=False)
    env = os.environ.copy()
    env["INSIGHTAT_TARGET_COMMIT"] = TARGET_COMMIT
    guard_command = [
        sys.executable,
        "-u",
        str(GUARD),
        scene,
        str(output),
        str(result_dir),
    ]
    (result_dir / "run-command.txt").write_text(
        " ".join(
            [
                f"INSIGHTAT_TARGET_COMMIT={TARGET_COMMIT}",
                "python3 -u",
                str(GUARD),
                scene,
                str(output),
                str(result_dir),
            ]
        )
        + "\n"
        + "  repository runner: "
        + " ".join(
            [
                str(REPO / "benchmarks/eth3d/run_wai_eth3d_batch.py"),
                str(DATA),
                str(output),
                "--isat-bin",
                str(REPO / "build"),
                "--scene",
                scene,
            ]
        )
        + "\n  isat_sfm arguments: -i <output>/prj/"
        + scene
        + "/images -w <output>/prj/"
        + scene
        + "/work --undistort --binary\n",
        encoding="utf-8",
    )
    print(f"START {scene}-{run_id}: {' '.join(guard_command)}", flush=True)
    process = subprocess.run(guard_command, cwd=REPO, env=env, check=False)
    (result_dir / "guard-process-exit.json").write_text(
        json.dumps({"exit_code": process.returncode}, indent=2) + "\n",
        encoding="utf-8",
    )

    poses_path = output / "prj" / scene / "poses.json"
    if poses_path.is_file():
        eval_dir = result_dir / "evaluation"
        eval_dir.mkdir(exist_ok=True)
        eval_command = [
            sys.executable,
            str(EVALUATOR),
            "--poses",
            str(poses_path),
            "--output-dir",
            str(eval_dir),
        ]
        (result_dir / "evaluation-command.txt").write_text(
            " ".join(eval_command) + "\n", encoding="utf-8"
        )
        with (result_dir / "evaluation.log").open("w", encoding="utf-8") as log:
            eval_process = subprocess.run(
                eval_command,
                cwd=REPO,
                stdout=log,
                stderr=subprocess.STDOUT,
                check=False,
            )
        (result_dir / "evaluation-process-exit.json").write_text(
            json.dumps({"exit_code": eval_process.returncode}, indent=2) + "\n",
            encoding="utf-8",
        )
    else:
        print(f"NO_POSES {scene}-{run_id}", flush=True)

    complete, validation = validate_run(scene, run_id)
    print(
        f"END {scene}-{run_id}: guard_exit={process.returncode} "
        f"registered={validation['registered']}/{validation['expected']} "
        f"complete={complete} issues={validation['issues']}",
        flush=True,
    )
    return complete, validation


def main() -> int:
    OUT_ROOT.mkdir(parents=True, exist_ok=True)
    (STORE / "runs").mkdir(parents=True, exist_ok=True)
    plan = {
        "target_commit": TARGET_COMMIT,
        "new_scenes": NEW_SCENES,
        "new_scenes_initial_runs": 1,
        "failure_or_anomaly_retries": 2,
        "delivery_area_extra_repetitions": 2,
        "delivery_area_run_ids": ["r3", "r4"],
        "serial_only": True,
        "distortion_control": "not run: no local original distorted ETH3D images/calibration found",
        "failure_definition": [
            "nonzero SfM/guard exit",
            "incomplete sparse model or missing undistorted output",
            "registered common poses fewer than all scene images",
            "invalid pose evaluation",
            "gross sanity deviation versus the external WAI SfM reference "
            "(position RMSE > 1 m or rotation RMSE > 10 degrees)",
        ],
        "metric_caveat": (
            "WAI reference poses are external SfM output, not independent survey GT; "
            "the sanity thresholds are retry triggers only."
        ),
    }
    (STORE / "run-plan.json").write_text(
        json.dumps(plan, indent=2, ensure_ascii=False) + "\n", encoding="utf-8"
    )
    statuses: list[dict[str, Any]] = []

    for scene in NEW_SCENES:
        ok, status = run_one(scene, "r1")
        statuses.append(status)
        if not ok:
            print(f"RETRY {scene}: initial failure/anomaly; running two additional attempts", flush=True)
            for run_id in ("r2", "r3"):
                _, retry_status = run_one(scene, run_id)
                statuses.append(retry_status)

    delivery_statuses: list[dict[str, Any]] = []
    for run_id in ("r3", "r4"):
        ok, status = run_one("delivery_area", run_id)
        statuses.append(status)
        delivery_statuses.append(status)
    if any(not item["complete"] for item in delivery_statuses):
        print("RETRY delivery_area: repeated run failure/anomaly; running two additional attempts", flush=True)
        for run_id in ("r5", "r6"):
            _, retry_status = run_one("delivery_area", run_id)
            statuses.append(retry_status)

    (STORE / "run-status.json").write_text(
        json.dumps(statuses, indent=2, ensure_ascii=False) + "\n", encoding="utf-8"
    )
    all_complete = all(item["complete"] for item in statuses)
    print(
        f"BATCH_FINISHED runs={len(statuses)} all_complete={all_complete}",
        flush=True,
    )
    return 0 if all_complete else 1


if __name__ == "__main__":
    raise SystemExit(main())
