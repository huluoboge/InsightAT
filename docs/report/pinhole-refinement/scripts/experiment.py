#!/usr/bin/env python3
import sys
from common import *

MAIN = [n for n in DATASETS if n != 'tum-fr1-xyz']
NEW = ['--track-mode', 'prebuilt', '--logical-tracks', '--pinhole-direct-match']

def frontend(name):
    d = W / name
    inp = d / 'input'
    ds = load(d / 'dataset.json')
    run(inp, 'create', [BASE/'isat_sfm', '-i', d/'images', '-w', inp, '--steps', 'create',
                        '--camera-model', 'brown', '--fix-intrinsics', '--io-threads', THREADS, '-v'])
    if not (inp/'calibrated.json').exists():
        p = load(inp/'images_all.json')
        p['cameras'] = ds['cameras']
        byname = {f['name']: f for f in ds['files']}
        for im in p['images']:
            c = byname[Path(im['path']).name]['camera_index']
            im['camera_index'] = c
            im['camera_id'] = c + 1
        save(inp/'images_all.json', p)
        save(inp/'calibrated.json', {'cameras': p['cameras']})
    run(inp, 'extract', [BASE/'isat_sfm', '--existing-task', '-w', inp, '--steps', 'extract',
                         '--fix-intrinsics', '--io-threads', THREADS, '-v'])
    run(inp, 'match', [BASE/'isat_sfm', '--existing-task', '-w', inp, '--steps', 'match',
                       '--fix-intrinsics', '--focal-from-geo', 'never', '--io-threads', THREADS, '-v'])
    if not (inp/'match_timing.json').exists():
        shutil.copy2(inp/'sfm_timing.json', inp/'match_timing.json')
    assert load(inp/'images_all.json')['cameras'] == ds['cameras']

def sfm(d, name, tracks, geo, extra, binary=None, seed=1, group='runs'):
    inp = d/'input'
    out = d/group/name
    (out/'sfm').mkdir(parents=True, exist_ok=True)
    cmd = [(binary or BIN)/'isat_incremental_sfm', '-t', d/'runs'/tracks/'tracks.isat_tracks',
           '-p', inp/'images_all.json', '-m', geo/'pairs.json', '-g', geo, '-f', inp/'feat',
           '-o', out/'sfm', '--fix-intrinsics', '--ba-threads', THREADS,
           '--random-seed', seed, '-v'] + list(extra)
    return run(out, 'sfm', cmd, check=False, timeout=1800)

def tracks(d, name, geo, new):
    inp = d/'input'
    out = d/'runs'/name
    out.mkdir(parents=True, exist_ok=True)
    cmd = [(BIN if new else BASE)/'isat_tracks', '-i', geo/'pairs.json', '-m', inp/'match',
           '-g', geo, '-l', inp/'images_all.json', '-o', out/'tracks.isat_tracks',
           '--min-track-length', '2', '--num-threads', THREADS, '-v']
    if new:
        cmd += ['--hierarchical-uf', '--pinhole-direct-match']
    return run(out, 'tracks', cmd)

def experiment(name):
    frontend(name)
    d = W/name
    inp = d/'input'
    cuda = inp/'geo'
    cpu = d/'runs'/'geo-cpu'
    cpu.mkdir(parents=True, exist_ok=True)
    run(d/'runs'/'cpu', 'geo', [BASE/'isat_geo', '-i', inp/'match/pairs_matched.json',
        '-m', inp/'match', '-o', cpu, '-l', inp/'images_all.json', '-t', '16',
        '--min-inliers', '10', '-j', THREADS, '--backend', 'poselib', '--estimate-h',
        '--twoview', '-v'])
    tracks(d, 'A-tracks', cuda, False)
    tracks(d, 'B-tracks', cpu, True)
    tracks(d, 'G-tracks', cuda, True)
    tracks(d, 'H-tracks', cpu, False)

    sfm(d, 'A', 'A-tracks', cuda, [], binary=BASE)
    sfm(d, 'B', 'B-tracks', cpu, NEW)
    cp = d/'runs'/'checkpoint'
    saved = sfm(d, 'Bsave', 'B-tracks', cpu,
                NEW + ['--final-refinement-save', cp, '--final-refinement-stop-after-save', 'on'])
    if saved['exit_code'] == 0:
        modes = {
            'C': ['--final-reregistration', 'on', '--high-precision-refinement', 'off'],
            'D': ['--final-reregistration', 'off', '--high-precision-refinement', 'on'],
            'E': ['--final-reregistration', 'on', '--high-precision-refinement', 'on'],
            'F': ['--final-refinement-ba-only', 'on'],
        }
        for mode, extra in modes.items():
            sfm(d, mode, 'B-tracks', cpu, NEW + ['--final-refinement-resume', cp] + extra)
    sfm(d, 'G', 'G-tracks', cuda, NEW)
    sfm(d, 'H', 'H-tracks', cpu, [], binary=BASE)
    print('DATASET DONE', name, flush=True)

if __name__ == '__main__':
    for n in sys.argv[1:] or ['euroc-v1-01', 'eth3d-office', 'eth3d-kicker',
                              'eth3d-courtyard', 'euroc-v1-03', 'eth3d-facade']:
        try:
            experiment(n)
        except Exception as e:
            import traceback
            traceback.print_exc()
            print('DATASET ERROR', n, repr(e), flush=True)
    print('ALL DONE', flush=True)
