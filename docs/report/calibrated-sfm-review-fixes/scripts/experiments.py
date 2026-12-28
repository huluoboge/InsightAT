#!/usr/bin/env python3
"""Run the full pipeline with one shared feature set per dataset."""
import csv
import hashlib
import json
import os
import shutil
import signal
import struct
import subprocess
import sys
import time
from pathlib import Path

F = Path(__file__).resolve().parent
B = F.parent
R = B / "InsightAT-calibrated-sfm-integration"
P = B / "pipeline-strategy-20261227"
VERSIONS = {
    "main": F / "main/build",
    "before": F / "before-bin",
    "fixed": R / "build",
}
SOURCES = {
    "eth3d-office": "default",
    "euroc-v1-01": "default",
    "tumvi-room1": "calibrated",
    "tumvi-room1-wide": "calibrated",
    "tumvi-mixed": "calibrated",
}


def load(p):
    return json.loads(Path(p).read_text())


def save(p, x):
    p = Path(p)
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(json.dumps(x, indent=2, ensure_ascii=False) + "\n")


def sha(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def env(version):
    e = dict(os.environ)
    e["LD_LIBRARY_PATH"] = (
        f"{VERSIONS[version]}:/usr/lib/x86_64-linux-gnu/libcudss/12:"
        "/usr/local/cuda-12.8/lib64"
    )
    for k in ["OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "NUMEXPR_NUM_THREADS"]:
        e[k] = "4"
    tmp = F / "tmp"
    tmp.mkdir(exist_ok=True)
    e["TMPDIR"] = str(tmp)
    return e


def read_idc(path):
    data = Path(path).read_bytes()
    size = struct.unpack_from("<Q", data, 8)[0]
    meta = json.loads(data[16 : 16 + size])
    offset = 16 + size
    offset += (-offset) % 8
    blobs = {
        b["name"]: data[offset + b["offset"] : offset + b["offset"] + b["size"]]
        for b in meta.get("blobs", [])
    }
    return meta, blobs


def prepare():
    manifest = {}
    for ds, variant in SOURCES.items():
        src = P / "runs" / ds / variant / "work"
        dst = F / "features" / ds
        if not dst.exists():
            (dst / "feat").mkdir(parents=True)
            for p in (src / "feat").iterdir():
                if p.is_file():
                    shutil.copy2(p, dst / "feat" / p.name)
            shutil.copy2(src / "images_all.json", dst / "images_all.json")
        manifest[ds] = dict(
            source=str(src.relative_to(B)),
            images=[im["path"] for im in load(dst / "images_all.json")["images"]],
            files={p.name: sha(p) for p in sorted((dst / "feat").iterdir())},
        )
    save(F / "features.json", manifest)
    if not (F / "data").exists():
        (F / "data").symlink_to(P / "data", target_is_directory=True)


def tools(version):
    src = VERSIONS[version]
    dst = F / "tools" / version
    if dst.exists():
        shutil.rmtree(dst)
    dst.mkdir(parents=True)
    for p in src.iterdir():
        if p.is_file() and (p.name.startswith("isat") or ".so" in p.name):
            if p.name != "isat_extract":
                (dst / p.name).symlink_to(p)
    wrapper = f"""#!{sys.executable}
import json, os, shutil, sys
from pathlib import Path
args = sys.argv[1:]
src = Path(os.environ["ISAT_SHARED_FEATURES"])
def opt(name):
    return args[args.index(name) + 1]
current = json.loads(Path(opt("-i")).read_text())
original = json.loads((src / "images_all.json").read_text())
def keys(j):
    return [(im.get("image_index"), im["path"]) for im in j["images"]]
if keys(current) != keys(original):
    sys.exit("Shared feature image order does not match")
out = Path(opt("-o"))
out.mkdir(parents=True, exist_ok=True)
for p in (src / "feat").iterdir():
    shutil.copy2(p, out / p.name)
Path(os.environ["ISAT_SHARED_FEATURES_LOG"]).write_text(
    json.dumps(dict(source=str(src), arguments=args), indent=2))
"""
    p = dst / "isat_extract"
    p.write_text(wrapper)
    p.chmod(0o755)
    return dst


def run(version, ds, variant):
    out = F / "runs" / ds / f"{version}--{variant}"
    if (out / "run.json").exists():
        return
    if out.exists():
        shutil.rmtree(out)
    out.mkdir(parents=True)
    d = P / "data" / ds
    work = out / "work"
    cmd = [
        str(F / "tools" / version / "isat_sfm"),
        "-i", str(d / "images"),
        "-w", str(work),
        "--io-threads", "4",
        "--ba-threads", "4",
        "--random-seed", "1",
        "--exhaustive-match",
    ]
    cal = ["--camera", str(d / "cameras.json")]
    variants = {
        "default": [],
        "default-unseeded": [],
        "default-on": ["--refine", "on"],
        "default-record": ["--refine", "record"],
        "default-reregister": ["--final-reregistration", "on"],
        "default-refine": ["--high-precision-refinement", "on"],
        "calibrated": cal,
        "calibrated-off": cal + ["--refine", "off"],
        "calibrated-cpu": cal + ["--geometry-backend", "cpu"],
        "calibrated-legacy-cuda": cal + ["--geometry-backend", "legacy-cuda"],
    }
    if version == "main" or variant == "default-unseeded":
        # origin/main does not provide --random-seed.
        i = cmd.index("--random-seed")
        del cmd[i : i + 2]
    if variant == "legacy-fisheye":
        cmd += ["--camera-model", "opencv_fisheye", "--from-k", str(d / "legacy-fisheye.json")]
    else:
        cmd += variants[variant]
    e = env(version)
    e["ISAT_SHARED_FEATURES"] = str(F / "features" / ds)
    e["ISAT_SHARED_FEATURES_LOG"] = str(out / "feature-reuse.json")
    print(time.strftime("%H:%M:%S"), "START", ds, version, variant, flush=True)
    start = time.time()
    with open(out / "run.stdout", "w") as so, open(out / "run.stderr", "w") as se:
        p = subprocess.Popen(
            ["/usr/bin/time", "-v", "-o", str(out / "run.time"), *cmd],
            stdout=so, stderr=se, env=e, cwd=R, start_new_session=True,
        )
        try:
            rc = p.wait(timeout=1800)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL)
            p.wait()
            rc = 124
    rec = dict(
        version=version, dataset=ds, variant=variant, command=cmd, exit_code=rc,
        wall_s=time.time() - start,
        started=time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(start)) + " UTC+8",
    )
    for line in (out / "run.time").read_text().splitlines():
        line = line.strip()
        if line.startswith("Maximum resident set size"):
            rec["peak_rss_mib"] = int(line.split(":")[1]) / 1024
        elif line.startswith("User time"):
            rec["user_s"] = float(line.split(":")[1])
        elif line.startswith("System time"):
            rec["system_s"] = float(line.split(":")[1])
    snap = out / "run-snapshot"
    snap.mkdir()
    for rel in [
        "result.json", "pipeline_config.json", "sfm_timing.json", "images_all.json",
        "incremental_sfm/poses.json", "incremental_sfm/run_config.json",
        "incremental_sfm/final_refinement/report.json",
        "incremental_sfm/final_refinement/checkpoint/checkpoint.json",
    ]:
        f = work / rel
        if f.exists():
            dst = snap / rel
            dst.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(f, dst)
    colmap = work / "incremental_sfm/colmap/sparse/0"
    if colmap.exists():
        shutil.copytree(colmap, snap / "incremental_sfm/colmap/sparse/0")
    expected = load(F / "features.json")[ds]["files"]
    actual = (
        {p.name: sha(p) for p in sorted((work / "feat").iterdir()) if p.is_file()}
        if (work / "feat").exists() else {}
    )
    rec["shared_features_verified"] = actual == expected
    save(out / "run.json", rec)
    result = load(work / "result.json") if (work / "result.json").exists() else {}
    print(
        time.strftime("%H:%M:%S"), "END", ds, version, variant, "exit", rc,
        f"{rec['wall_s']:.1f}s",
        json.dumps({k: result.get(k) for k in ["status", "registered_images", "sparse_points"]}),
        "features", rec["shared_features_verified"], flush=True,
    )
    if rc:
        print("\n".join((out / "run.stderr").read_text(errors="replace").splitlines()[-15:]), flush=True)


def matrix(version):
    jobs = []
    for ds in ["eth3d-office", "euroc-v1-01"]:
        jobs.append((ds, "default-unseeded"))
    if version == "main":
        return jobs
    for ds in ["eth3d-office", "euroc-v1-01"]:
        jobs.append((ds, "default"))
    for row in csv.DictReader(open(P / "summary.csv")):
        ds, v = row["dataset"], row["run"]
        if v in ("baseline", "baseline-fisheye"):
            continue
        if v == "legacy-fisheye":
            jobs.append((ds, v))
            continue
        if version == "before" and v in (
            "default-record", "default-reregister", "default-refine", "calibrated-legacy-cuda"
        ):
            continue
        if (ds, v) not in jobs:
            jobs.append((ds, v))
    return jobs


if __name__ == "__main__":
    prepare()
    if sys.argv[1] == "prepare":
        sys.exit()
    version = sys.argv[1]
    tools(version)
    jobs = [tuple(a.split(":")) for a in sys.argv[2:]] or matrix(version)
    for ds, variant in jobs:
        run(version, ds, variant)
