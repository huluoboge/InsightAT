#!/usr/bin/env python3
"""Run one full ETH3D SfM pipeline with hard resource floors and RSS ceiling."""

from __future__ import annotations

import csv
import json
import os
import shutil
import signal
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path


REPO = Path("/home/recon/Git/04jones/InsightAT")
DATASET = Path("/home/recon/vrdata2/000_open_datasets/ETH3D/wai_eth3d")
HOME_DISK = Path("/home/recon/data")
TMP_DISK = Path("/tmp")
RSS_LIMIT = 10 * 1024**3
MEM_AVAILABLE_FLOOR = 12 * 1024**3
HOME_FREE_FLOOR = 20 * 1024**3
TMP_FREE_FLOOR = 5 * 1024**3


def proc_tree(root_pid: int) -> list[int]:
    parent_by_pid: dict[int, int] = {}
    for entry in Path("/proc").iterdir():
        if not entry.name.isdigit():
            continue
        try:
            stat = (entry / "stat").read_text()
            fields = stat[stat.rfind(")") + 2 :].split()
            parent_by_pid[int(entry.name)] = int(fields[1])
        except (OSError, ValueError, IndexError):
            continue
    descendants = {root_pid}
    changed = True
    while changed:
        changed = False
        for pid, parent in parent_by_pid.items():
            if parent in descendants and pid not in descendants:
                descendants.add(pid)
                changed = True
    return sorted(descendants)


def rss_bytes(pids: list[int]) -> int:
    page_size = os.sysconf("SC_PAGE_SIZE")
    total = 0
    for pid in pids:
        try:
            resident_pages = int(
                (Path("/proc") / str(pid) / "statm").read_text().split()[1]
            )
            total += resident_pages * page_size
        except (OSError, ValueError, IndexError):
            continue
    return total


def mem_available_bytes() -> int:
    for line in Path("/proc/meminfo").read_text().splitlines():
        if line.startswith("MemAvailable:"):
            return int(line.split()[1]) * 1024
    raise RuntimeError("MemAvailable not found")


def terminate_process_group(process: subprocess.Popen[bytes]) -> None:
    try:
        os.killpg(process.pid, signal.SIGTERM)
    except ProcessLookupError:
        return
    try:
        process.wait(timeout=20)
    except subprocess.TimeoutExpired:
        try:
            os.killpg(process.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        process.wait()


def main() -> int:
    if len(sys.argv) != 4:
        print(
            "usage: run_with_resource_guard.py <scene> <output-root> <results-root>",
            file=sys.stderr,
        )
        return 2
    scene = sys.argv[1]
    output_root = Path(sys.argv[2]).resolve()
    results_root = Path(sys.argv[3]).resolve()
    allowed_scenes = {
        "courtyard",
        "delivery_area",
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
        "terrains",
    }
    if scene not in allowed_scenes:
        raise ValueError(f"unexpected scene: {scene}")
    output_root.mkdir(parents=True, exist_ok=True)
    results_root.mkdir(parents=True, exist_ok=True)

    command = [
        sys.executable,
        "-u",
        str(REPO / "benchmarks/eth3d/run_wai_eth3d_batch.py"),
        str(DATASET),
        str(output_root),
        "--isat-bin",
        str(REPO / "build"),
        "--scene",
        scene,
    ]
    log_path = results_root / f"runner-{scene}.log"
    resource_path = results_root / f"resource-usage-{scene}.csv"
    summary_path = results_root / f"resource-summary-{scene}.json"
    max_rss = 0
    min_available: int | None = None
    min_home_free: int | None = None
    min_tmp_free: int | None = None
    stop_reason = ""
    started = datetime.now().astimezone().isoformat()

    with log_path.open("w", encoding="utf-8") as log, resource_path.open(
        "w", encoding="utf-8", newline=""
    ) as resource_file:
        log.write("COMMAND: " + json.dumps(command, ensure_ascii=False) + "\n")
        log.write(
            f"TARGET_COMMIT: {os.environ.get('INSIGHTAT_TARGET_COMMIT', 'unknown')}\n"
        )
        log.flush()
        writer = csv.writer(resource_file)
        writer.writerow(
            [
                "timestamp_local",
                "process_tree_rss_bytes",
                "mem_available_bytes",
                "home_free_bytes",
                "tmp_free_bytes",
                "active_descendant_pids",
            ]
        )
        resource_file.flush()
        process = subprocess.Popen(
            command,
            cwd=REPO,
            stdout=log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        while process.poll() is None:
            pids = proc_tree(process.pid)
            current_rss = rss_bytes(pids)
            available = mem_available_bytes()
            home_free = shutil.disk_usage(HOME_DISK).free
            tmp_free = shutil.disk_usage(TMP_DISK).free
            max_rss = max(max_rss, current_rss)
            min_available = available if min_available is None else min(min_available, available)
            min_home_free = home_free if min_home_free is None else min(min_home_free, home_free)
            min_tmp_free = tmp_free if min_tmp_free is None else min(min_tmp_free, tmp_free)
            writer.writerow(
                [
                    datetime.now().astimezone().isoformat(),
                    current_rss,
                    available,
                    home_free,
                    tmp_free,
                    ";".join(map(str, pids)),
                ]
            )
            resource_file.flush()
            if current_rss >= RSS_LIMIT:
                stop_reason = "process-tree RSS reached 10 GiB"
            elif available < MEM_AVAILABLE_FLOOR:
                stop_reason = "MemAvailable fell below 12 GiB"
            elif home_free < HOME_FREE_FLOOR:
                stop_reason = "home filesystem free space fell below 20 GiB"
            elif tmp_free < TMP_FREE_FLOOR:
                stop_reason = "tmp filesystem free space fell below 5 GiB"
            if stop_reason:
                log.write(f"RESOURCE_GUARD_STOP: {stop_reason}\n")
                log.flush()
                terminate_process_group(process)
                break
            time.sleep(1.0)
        exit_code = process.wait()

    scene_project = output_root / "prj" / scene
    work = scene_project / "work"
    artifacts = results_root / "artifacts"
    artifacts.mkdir(parents=True, exist_ok=True)
    for source, name in (
        (scene_project / "run.json", "run.json"),
        (scene_project / "poses.json", "poses.json"),
        (work / "sfm_timing.json", "sfm_timing.json"),
        (work / "images_all.json", "images_all.json"),
        (work / "logs", "stage-logs"),
        (work / "incremental_sfm" / "poses.json", "estimated-poses.json"),
        (work / "incremental_sfm" / "logs", "sfm-logs"),
    ):
        if source.is_file():
            shutil.copy2(source, artifacts / name)
        elif source.is_dir():
            shutil.copytree(source, artifacts / name, dirs_exist_ok=True)
    sfm_log = scene_project / "isat_sfm.log"
    if sfm_log.is_file():
        shutil.copy2(sfm_log, artifacts / "isat_sfm.log")

    summary = {
        "scene": scene,
        "started_at_local": started,
        "finished_at_local": datetime.now().astimezone().isoformat(),
        "target_commit": os.environ.get("INSIGHTAT_TARGET_COMMIT", "unknown"),
        "command": command,
        "exit_code": exit_code,
        "stop_reason": stop_reason,
        "max_process_tree_rss_bytes": max_rss,
        "min_mem_available_bytes": min_available,
        "min_home_free_bytes": min_home_free,
        "min_tmp_free_bytes": min_tmp_free,
        "limits": {
            "process_tree_rss_bytes": RSS_LIMIT,
            "mem_available_floor_bytes": MEM_AVAILABLE_FLOOR,
            "home_free_floor_bytes": HOME_FREE_FLOOR,
            "tmp_free_floor_bytes": TMP_FREE_FLOOR,
        },
        "log": str(log_path),
        "resource_samples": str(resource_path),
        "artifacts": str(artifacts),
        "image_or_feature_cache_copied_to_evidence": False,
    }
    summary_path.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(summary, indent=2), flush=True)
    return exit_code if not stop_reason else 128 + signal.SIGTERM


if __name__ == "__main__":
    raise SystemExit(main())
