#!/usr/bin/env python3
"""Summarize ETH3D initialization diagnostics and invalid bundle-adjustment observations."""
import re
from experiments import F, load, save


def initialization(path):
    text = path.read_text(errors="replace")
    candidates = []
    for line in text.splitlines():
        m = re.search(r"Trying first image (\d+) .*?, (\d+) second candidates", line)
        if m:
            candidates.append(dict(first_image=int(m[1]), second_candidates=int(m[2])))
        if "fallback pass 1" in line:
            break
    accepted = [line.split("]", 1)[-1].strip() for line in text.splitlines()
                if "ACCEPTED pair" in line]
    errors = [line.split("]", 1)[-1].strip() for line in text.splitlines()
              if line.startswith("E") and re.match(r"E\d{4} ", line)]
    return dict(first_pass_candidates=candidates, accepted=accepted, errors=errors[-8:])


def main():
    d = dict(eth3d_initialization={})
    for name in ["diagnostic-main", "diagnostic-before-verbose",
                 "diagnostic-main-on-before", "diagnostic-before-on-main"]:
        p = F / name / "diagnostic.log"
        if p.exists():
            d["eth3d_initialization"][name] = initialization(p)
    d["bundle_adjustment_logs"] = {}
    for out in sorted((F / "runs").glob("*/*")):
        if not (out / "run.json").exists():
            continue
        counts = dict(invalid_solution=0, retry=0, removed_invalid=0)
        files = [out / "run.stderr"] + [
            p for p in (out / "work/logs").rglob("*") if p.is_file()
        ]
        # Pipeline logs can duplicate stderr; count each source separately below.
        per_source = {}
        for source, group in [("stderr", files[:1]), ("work_logs", files[1:])]:
            c = dict(counts)
            for p in group:
                for line in p.read_text(errors="replace").splitlines():
                    if "invalid pixel-domain solution" in line:
                        c["invalid_solution"] += 1
                    if "global_bundle_analytic: retrying without" in line:
                        c["retry"] += 1
                    m = re.search(r"removed (\d+) invalid pixel-domain observations", line)
                    if m:
                        c["removed_invalid"] += int(m[1])
            per_source[source] = c
        d["bundle_adjustment_logs"][f"{out.parent.name}/{out.name}"] = per_source
    save(F / "diagnostics.json", d)


if __name__ == "__main__":
    main()
