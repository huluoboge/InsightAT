#!/usr/bin/env python3
"""Archive the primary records of the 2026-12-27 fisheye experiments.

Run from any directory on the machine that holds the original experiment outputs.
The archives preserve the original directory names and file contents.
"""
import csv, hashlib, io, json, os, subprocess, tarfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

B = Path('/home/recon/Git/04jones/insightat-branches/feature-fisheye')
S = Path('/run/user/1000/cursor_agent_stores/bc-15321764-1267-47d4-b5f9-05db552b423c/files')
OUT = Path(__file__).resolve().parent
GROUPS = [
    'dual-track-out-20261226',
    'room2-prebuilt-diag-20261227',
    'room2-error-cause-20261227',
    'room2-ba-replay-20261227',
    'fisheye-confidence-20261227',
    'fisheye-final-refinement-20261227',
    'fisheye-generalization-20261227',
]
TEXT = {'.json', '.jsonl', '.ndjson', '.log', '.txt', '.csv', '.py', '.sh', '.cpp',
        '.h', '.md', '.out', '.time', '.yaml', '.yml', '.patch', '.sha256'}
NAMES = {'exit_code', 'SHA256SUMS'}
FRONTEND = {'feat', 'feat_retrieval', 'match', 'geo', 'retrieval_match_work', 'images'}
OLD_PATCH = '45cdbb7db4fd74002dd23d136ef186d8245ccf9d75cb820e7e4951ca766f31ee'

def sha(b):
    return hashlib.sha256(b).hexdigest()

def include(p, rel):
    parts = set(rel.parts[:-1])
    if '__pycache__' in parts:
        return False
    if p.name == 'fisheye-main-dirty-20261226.patch':
        return False
    if 'colmap' in parts or 'bundler' in parts:
        return False
    if parts & FRONTEND:
        return p.suffix in {'.log', '.time'} or p.name == 'matching_extract_meta.json'
    if p.suffix in TEXT or p.name in NAMES:
        return True
    if p.suffix in {'.pkl', '.npz', '.isat_ba'}:
        return p.stat().st_size < 100_000_000
    if p.name.startswith('snapshots.jsonl'):
        return True
    return False

def collect():
    groups = {}
    excluded = []
    binaries = []
    for g in GROUPS:
        items = []
        root = B / g
        for d, ds, fs in os.walk(root):
            ds.sort()
            rel_d = Path(d).relative_to(B)
            # Do not traverse millions of individual feature and match files.
            keep = []
            for x in ds:
                p = Path(d) / x
                if p.is_symlink():
                    excluded.append((str(p.relative_to(B)), 0, 'symlink'))
                elif x in FRONTEND or x in {'__pycache__', 'colmap', 'bundler'}:
                    excluded.append((str(p.relative_to(B)) + '/', '', 'directory excluded'))
                    if x == 'feat' and (p / 'matching_extract_meta.json').is_file():
                        q = p / 'matching_extract_meta.json'
                        items.append((q, str(q.relative_to(B))))
                else:
                    keep.append(x)
            ds[:] = keep
            for f in sorted(fs):
                p = Path(d) / f
                rel = p.relative_to(B)
                if p.is_symlink():
                    excluded.append((str(rel), 0, 'symlink'))
                    continue
                if include(p, rel):
                    items.append((p, str(rel)))
                else:
                    excluded.append((str(rel), p.stat().st_size, 'dataset, reconstruction, or compiled file'))
                    with p.open('rb') as h:
                        magic = h.read(4)
                    if magic == b'\x7fELF':
                        binaries.append(p)
        groups[g] = items

    # Supplemental records: temporary analysis outputs not already stored with the experiments.
    known = set()
    for items in groups.values():
        for p, _ in items:
            known.add(sha(p.read_bytes()))
    extra = []

    def add_extra(p, name):
        if not p.is_file() or p.is_symlink():
            return
        if p.name == 'fisheye-main-dirty-20261226.patch':
            return
        b = p.read_bytes()
        h = sha(b)
        if h in known or h == OLD_PATCH:
            return
        known.add(h)
        extra.append((p, name))

    for t in ['room2-prebuilt-diag', 'room2-cause', 'room2-ba-replay']:
        for p in sorted((Path('/tmp') / t).rglob('*')):
            if '__pycache__' in p.parts or not p.is_file():
                continue
            if p.suffix in TEXT or p.name in NAMES:
                add_extra(p, 'supplemental/tmp/' + str(p.relative_to('/tmp')))
            elif p.suffix == '.pkl' and p.stat().st_size < 10_000_000:
                add_extra(p, 'supplemental/tmp/' + str(p.relative_to('/tmp')))
    patterns = ['consistency_breakdown.*', 'dual-build*.log', 'dual-cli-*.log', 'dual-ctest.log',
                'dual-final-*', 'dual-rebuild.log', 'ctest-phases45.log', 'perf[2-5].txt',
                'eval-a.txt', 'refine*.log', 'refine-build.exit', 'build-debug.log',
                'detail-plan.md', 'fisheye-plan-before.md', 'plan-before-detail.md',
                'build4.log', 'build5.log', 'build6.log', 'build-all.log', 'build-commit.log']
    for pat in patterns:
        for p in sorted(Path('/tmp').glob(pat)):
            add_extra(p, 'supplemental/tmp/' + p.name)
    for name in ['dual-track-modes.plan.md', 'fisheye-reregistration-high-precision.plan.md']:
        add_extra(S / 'plans' / name, 'supplemental/plans/' + name)
    # Remaining development records and the preceding day's analysis scripts.
    for name in ['cmp_runs.py', 'cmake.log', 'pipeline.diff', 'pipe.diff', 'refine_setup.txt',
                 'final-refinement-usage.md', 'dual-track-journal-intro.md',
                 'report_head.md', 'report_tail.md', 'phase2.py']:
        add_extra(Path('/tmp') / name, 'supplemental/tmp/' + name)
    groups['supplemental'] = extra

    previous = []
    for t in ['room2-analysis', 'track-study']:
        for p in sorted((Path('/tmp') / t).iterdir()):
            if p.is_file() and not p.is_symlink() and p.suffix in {'.py', '.cpp', '.h', '.md', '.json', '.txt'}:
                previous.append((p, 'previous-day/' + str(p.relative_to('/tmp'))))
    groups['previous-day'] = previous

    refs = []
    for k in (1, 2):
        sc = Path(f'/home/recon/data/00scene/sfm/tumvi/dataset-room{k}_512_16')
        for rel in ['mav0/mocap0/data.csv', 'dso/camchain.yaml']:
            p = sc / rel
            if p.is_file():
                refs.append((p, f'reference/room{k}/{rel}'))
        src = B / ('direct-match-out-20261225/room1-full' if k == 1 else
                   'direct-match-out-20261226/room2-full')
        for rel in ['images_all.json', 'K.json']:
            p = src / rel
            if p.is_file():
                refs.append((p, f'reference/room{k}/{rel}'))
    groups['reference'] = refs
    return groups, excluded, binaries

def write_archive(g, items):
    target = OUT / f'{g}.tar.xz'
    manifest = []
    proc = subprocess.Popen(['xz', '-T2', '-3', '-c'], stdin=subprocess.PIPE,
                            stdout=target.open('wb'))
    with tarfile.open(fileobj=proc.stdin, mode='w|', format=tarfile.PAX_FORMAT) as tf:
        for p, name in items:
            b = p.read_bytes()
            h = sha(b)
            if h == OLD_PATCH:
                continue
            info = tarfile.TarInfo(name)
            info.size = len(b)
            info.mtime = int(p.stat().st_mtime)
            info.mode = 0o644
            tf.addfile(info, io.BytesIO(b))
            manifest.append([g + '.tar.xz', name, len(b), h, str(p)])
    proc.stdin.close()
    if proc.wait() != 0:
        raise RuntimeError(g)
    print(g, len(manifest), target.stat().st_size, flush=True)
    return manifest

def main():
    groups, excluded, binaries = collect()
    with ThreadPoolExecutor(max_workers=4) as ex:
        results = list(ex.map(lambda kv: write_archive(*kv), groups.items()))
    with (OUT / 'manifest.csv').open('w', newline='') as f:
        w = csv.writer(f, lineterminator='\n')
        w.writerow(['archive', 'path', 'bytes', 'sha256', 'original_path'])
        for r in results:
            w.writerows(r)
    with (OUT / 'excluded.csv').open('w', newline='') as f:
        w = csv.writer(f, lineterminator='\n')
        w.writerow(['original_path_relative_to_experiment_root', 'bytes', 'reason'])
        w.writerows(excluded)
    with (OUT / 'binaries.csv').open('w', newline='') as f:
        w = csv.writer(f, lineterminator='\n')
        w.writerow(['original_path_relative_to_experiment_root', 'bytes', 'sha256'])
        for p in binaries:
            h = hashlib.sha256()
            with p.open('rb') as src:
                for chunk in iter(lambda: src.read(1 << 20), b''):
                    h.update(chunk)
            w.writerow([str(p.relative_to(B)), p.stat().st_size, h.hexdigest()])

if __name__ == '__main__':
    main()
