#!/usr/bin/env python3
import sys, json, copy
from pathlib import Path

B = Path('/home/recon/Git/04jones/insightat-branches/feature-fisheye')
W = B/'pinhole-calibrated-20261227'
P = B/'pinhole-eval-20261227'
BIN = W/'bin'
sys.path.insert(0, str(P))
from common import run, load, save, THREADS

METHODS = ['old-cpu', 'old-cuda', 'new-cpu', 'new-cuda']
NEW = ['--track-mode', 'prebuilt', '--logical-tracks', '--pinhole-direct-match']
FINAL = ['--final-reregistration', 'on', '--high-precision-refinement', 'on']

def event(path, kind):
    if not Path(path).exists():
        return {}
    found = {}
    for line in Path(path).read_text(errors='replace').splitlines():
        if line.startswith('ISAT_EVENT '):
            try:
                e = json.loads(line[len('ISAT_EVENT '):])
            except json.JSONDecodeError:
                continue
            if e.get('type') == kind:
                found = e.get('data', {})
    return found

def geometry_cmd(d, out, method, threshold, binary=BIN, pairs=None):
    inp = d/'input'
    pairs = pairs or inp/'match/pairs_matched.json'
    cuda = method.endswith('cuda')
    cmd = [binary/('isat_geo_cuda' if cuda else 'isat_geo'),
           '-i', pairs, '-m', inp/'match', '-o', out, '-l', inp/'images_all.json',
           '-t', str(threshold), '--min-inliers', '10', '-j', str(THREADS)]
    if not cuda:
        cmd += ['--backend', 'poselib', '--estimate-h', '--twoview']
    if method.startswith('new'):
        cmd += ['--calibrated-pinhole']
    return cmd

def sfm_cmd(d, out, geo, tracks, extra):
    (out/'sfm').mkdir(parents=True, exist_ok=True)
    inp = d/'input'
    return [BIN/'isat_incremental_sfm', '-t', tracks, '-p', inp/'images_all.json',
            '-m', geo/'pairs.json', '-g', geo, '-f', inp/'feat', '-o', out/'sfm',
            '--fix-intrinsics', '--ba-threads', str(THREADS), '--random-seed', '1', '-v'] + extra

def one(name, method, threshold, full=True):
    d = P/name
    inp = d/'input'
    out = W/name/f'{method}-{threshold}'
    geo = out/'geo'
    geo.mkdir(parents=True, exist_ok=True)
    run(out, 'geo', geometry_cmd(d, geo, method, threshold))
    tr = out/'tracks.isat_tracks'
    cmd = [BIN/'isat_tracks', '-i', geo/'pairs.json', '-m', inp/'match', '-g', geo,
           '-l', inp/'images_all.json', '-o', tr, '--min-track-length', '2',
           '--num-threads', str(THREADS), '--hierarchical-uf', '--pinhole-direct-match', '-v']
    if method.startswith('new'):
        cmd += ['--calibrated-pinhole']
    if run(out, 'tracks', cmd, check=False)['exit_code']:
        return
    if full:
        saved = run(out, 'sfm', sfm_cmd(d, out, geo, tr, NEW + [
            '--final-refinement-save', out/'checkpoint',
            '--final-refinement-stop-after-save', 'on']), check=False)
        if saved['exit_code'] == 0 and (out/'checkpoint').exists():
            final = out/'final'
            run(final, 'sfm', sfm_cmd(d, final, geo, tr, NEW + [
                '--final-refinement-resume', out/'checkpoint'] + FINAL), check=False)
    else:
        run(out, 'sfm', sfm_cmd(d, out, geo, tr, NEW), check=False)

if __name__ == '__main__':
    args = sys.argv[1:]
    if args and args[0] == 'one':
        one(args[1], args[2], int(args[3]))
    else:
        names = args or ['euroc-v1-03', 'euroc-v1-01', 'eth3d-office']
        for name in names:
            thresholds = [16] if name == 'eth3d-office' else [16, 8, 4]
            for threshold in thresholds:
                for method in METHODS:
                    try:
                        one(name, method, threshold)
                    except Exception:
                        import traceback
                        traceback.print_exc()
        print('ALL DONE', flush=True)
