#!/usr/bin/env python3
"""Archive review-fix experiments, excluding images and large intermediate files."""
import gzip
import json
import os
import platform
import shutil
import subprocess
import tarfile
from pathlib import Path

from experiments import F, P, R, VERSIONS, save, sha

D = R / "docs/report/calibrated-sfm-review-fixes"


def command(args):
    return subprocess.run(args, cwd=R, capture_output=True, text=True).stdout.strip()


def add_tree(tar, root, base=F):
    if not root.exists():
        return
    for p in sorted(root.rglob("*")):
        if p.is_file() and not p.is_symlink():
            tar.add(p, arcname=str(p.relative_to(base)), recursive=False)


def main():
    data, scripts = D / "data", D / "scripts"
    data.mkdir(parents=True, exist_ok=True)
    scripts.mkdir(parents=True, exist_ok=True)
    for name in ["summary.csv", "features.json", "environment.json"]:
        if (F / name).exists():
            shutil.copy2(F / name, data / name)
    for name in ["summary.json", "comparisons.json", "seed-evaluation.json",
                 "standalone-geometry.json", "standalone-export.json",
                 "standalone-retrieval.json", "diagnostics.json", "export-detail.json"]:
        if (F / name).exists():
            with gzip.GzipFile(data / (name + ".gz"), "wb", mtime=0) as f:
                f.write((F / name).read_bytes())

    with tarfile.open(data / "results.tar.gz", "w:gz") as tar:
        for ds in sorted((P / "data").iterdir()):
            if ds.is_dir():
                for rel in ["dataset.json", "cameras.json", "evaluation/ground_truth.json"]:
                    if (ds / rel).exists():
                        tar.add(ds / rel, arcname=str(Path("data") / ds.name / rel))
        for out in sorted((F / "runs").glob("*/*")):
            if not out.is_dir():
                continue
            for p in sorted(out.iterdir()):
                if p.is_file() and p.suffix in [".json", ".stdout", ".stderr", ".time"]:
                    tar.add(p, arcname=str(p.relative_to(F)))
            add_tree(tar, out / "run-snapshot")
            w = out / "work"
            add_tree(tar, w / "logs")
            for p in sorted((w / "incremental_sfm/final_refinement").glob("rejected_candidate_*.json")):
                tar.add(p, arcname=str(p.relative_to(F)))
            if (w / "pipeline_stages.json").exists():
                tar.add(w / "pipeline_stages.json",
                        arcname=str((w / "pipeline_stages.json").relative_to(F)))
            for p in sorted((w / "seed_eval_all").glob("*.json")):
                tar.add(p, arcname=str(p.relative_to(F)))
        for root in [F / "standalone"]:
            if root.exists():
                for p in sorted(root.rglob("*")):
                    if p.is_file() and p.suffix in [".log", ".json"]:
                        tar.add(p, arcname=str(p.relative_to(F)))
        for root in sorted(F.glob("diagnostic-*")):
            if root.is_dir() and (root / "diagnostic.log").exists():
                tar.add(root / "diagnostic.log", arcname=str((root / "diagnostic.log").relative_to(F)))
        for p in sorted(F.iterdir()):
            if p.is_file() and p.suffix in [".log", ".txt"] and not p.name.startswith(("current-", "geo.")):
                tar.add(p, arcname=p.name)
        for p in sorted((F / "gui").glob("*")):
            if p.is_file():
                tar.add(p, arcname=str(p.relative_to(F)))
        for p in sorted((F / "cli-gui").glob("*")):
            if p.is_file() and p.suffix == ".log":
                tar.add(p, arcname=str(p.relative_to(F)))
        for name in ["compile.log"]:
            p = F / "ba-cuda-check" / name
            if p.exists():
                tar.add(p, arcname=str(p.relative_to(F)))

    for name in ["experiments.py", "compare.py", "standalone.py", "archive.py", "diagnostics.py",
             "export_detail.py", "tables.py", "write_report.py"]:
        if (F / name).exists():
            shutil.copy2(F / name, scripts / name)
    shutil.copy2(P / "evaluate.py", scripts / "evaluate.py")
    shutil.copy2(F / "cli-gui/gui-test.js", scripts / "gui-test.js")
    shutil.copy2(F / "cli-gui/electron-wrapper.js", scripts / "electron-wrapper.js")
    print("archived", data)


def environment():
    cpu = ""
    for line in Path("/proc/cpuinfo").read_text().splitlines():
        if line.startswith("model name"):
            cpu = line.split(":", 1)[1].strip()
            break
    binaries = {}
    for label, folder in VERSIONS.items():
        binaries[label] = {
            p.name: sha(p) for p in sorted(folder.iterdir())
            if p.is_file() and (p.name.startswith("isat") or ".so" in p.name)
            and os.access(p, os.X_OK)
        }
    changed = command(["git", "diff", "--name-only", "HEAD"]).splitlines()
    changed += command(["git", "ls-files", "--others", "--exclude-standard", "src", "sfm-gui"]).splitlines()
    source = {
        name: sha(R / name) for name in sorted(set(changed))
        if (R / name).is_file() and name.startswith(("src/", "sfm-gui/"))
    }
    save(F / "environment.json", dict(
        branch=command(["git", "branch", "--show-current"]),
        reviewed_commit="a9a856f6807f5ff06e8d7c723320772b421e428e",
        origin_main=command(["git", "-C", str(F / "main"), "rev-parse", "HEAD"]),
        previous_report_baseline="0c2835b",
        cpu=cpu, logical_cpus=os.cpu_count(),
        gpu=command(["nvidia-smi", "--query-gpu=name,memory.total", "--format=csv,noheader"]),
        platform=platform.platform(), threads=4,
        cuda_bundle_adjustment_enabled=(R / "third_party/cuda-ba/CMakeLists.txt").exists(),
        binaries=binaries, source_sha256=source))


if __name__ == "__main__":
    import sys
    if len(sys.argv) > 1 and sys.argv[1] == "environment":
        environment()
    else:
        main()
