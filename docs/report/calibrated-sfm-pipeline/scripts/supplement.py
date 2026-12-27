#!/usr/bin/env python3
"""Standalone postprocessing, legacy recovery, GUI compatibility, queries, and cleanup."""
import copy
import hashlib
import json
import shutil
import subprocess
from pathlib import Path

from run import E, NEW, execute, load, save, env

checks = {}

def record(name, ok, **details):
    checks[name] = dict(passed=bool(ok), **details)
    save(E/'supplement.json', checks)
    print(name, 'PASS' if ok else 'FAIL', json.dumps(details, ensure_ascii=False)[:1000], flush=True)

def query(tool, args, expected=0, extra_env=None):
    e = env()
    if extra_env:
        e.update(extra_env)
    cmd = [str(NEW/tool)] + [str(a) for a in args]
    p = subprocess.run(cmd, capture_output=True, text=True, env=e)
    events = []
    other = []
    for line in p.stdout.splitlines():
        if line.startswith('ISAT_EVENT '):
            events.append(json.loads(line[11:]))
        elif line.strip():
            other.append(line)
    return dict(command=cmd, exit_code=p.returncode, events=events, other_stdout=other,
                stderr=p.stderr[-3000:])

def copy_work(src, name):
    out = E/'supplement'/name
    if out.exists():
        shutil.rmtree(out)
    out.mkdir(parents=True)
    shutil.copytree(src/'work', out/'work', symlinks=True)
    return out

def sha(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()

def poses(out, stage='run'):
    return load(out/f'{stage}-snapshot/incremental_sfm/poses.json')

def main():
    eth = E/'runs/eth3d-office'

    # Legacy baseline work directory: no checkpoint and no verified match graph.
    out = copy_work(eth/'baseline', 'legacy-default')
    graphs = list((out/'work/tracks').glob('*.isat_cg'))
    for g in graphs:
        g.unlink()
    tracks_before = sha(out/'work/tracks/tracks.isat_tracks')
    r = execute(out, [NEW/'isat_sfm', '-w', out/'work', '--steps', 'final_refinement',
                      '--refine', 'on', '--ba-threads', '4', '--random-seed', '1'])
    res = load(out/'work/result.json')
    record('legacy_default_standalone', r['exit_code'] == 0 and res['status'] == 'completed'
           and (out/'work/incremental_sfm/final_refinement/checkpoint/checkpoint.json').exists()
           and sha(out/'work/tracks/tracks.isat_tracks') == tracks_before,
           removed_graphs=len(graphs), result=res)

    # Replay from the saved incremental checkpoint.
    out2 = copy_work(eth/'default-on', 'checkpoint-default')
    cp = out2/'work/incremental_sfm/final_refinement/checkpoint/checkpoint.json'
    before = sha(cp)
    r = execute(out2, [NEW/'isat_sfm', '-w', out2/'work', '--steps', 'final_refinement',
                       '--refine', 'on', '--ba-threads', '4', '--random-seed', '1'])
    same = r['exit_code'] == 0 and poses(out2)['poses'] == poses(eth/'default-on')['poses']
    record('checkpoint_replay', r['exit_code'] == 0 and cp.exists(),
           poses_identical_to_full_run=same, checkpoint_unchanged=before == sha(cp),
           result=load(out2/'work/result.json'))

    # GUI-created default task.
    out4 = copy_work(eth/'default', 'gui-default')
    save(out4/'work/isat_pipeline_options.json',
         dict(fix_intrinsics=False, camera_mode='auto', updatedAt='2026-12-27T00:00:00Z'))
    r = execute(out4, [NEW/'isat_sfm', '--existing-task', '-w', out4/'work', '-v',
                       '--undistort', '--binary', '--steps', 'incremental_sfm,undistort',
                       '--ba-threads', '4', '--random-seed', '1'])
    record('gui_default_task', r['exit_code'] == 0 and
           not (out4/'work/pipeline_config.json').exists(),
           result=load(out4/'work/result.json'))

    # Relative job file and retrieval matching (disable automatic exhaustive matching).
    out5 = E/'supplement/retrieval-job'
    if out5.exists():
        shutil.rmtree(out5)
    out5.mkdir(parents=True)
    d = E/'data/tumvi-mixed'
    shutil.copy2(d/'cameras.json', out5/'cameras.json')
    save(out5/'job.json', dict(input=str(d/'images'), work='work', camera='cameras.json',
                               auto_exhaustive_max_images=0, io_threads=4, ba_threads=4,
                               random_seed=1, geometry_backend='cpu'))
    r = execute(out5, [NEW/'isat_sfm', '--params', out5/'job.json'])
    record('relative_job_retrieval_cpu_mixed', r['exit_code'] == 0,
           result=load(out5/'work/result.json') if (out5/'work/result.json').exists() else None)

    # GUI-style continuation of a CLI-created calibrated task.
    out3 = copy_work(out5, 'gui-mixed')
    save(out3/'work/isat_pipeline_options.json',
         dict(fix_intrinsics=False, camera_mode='auto', updatedAt='2026-12-27T00:00:00Z'))
    r = execute(out3, [NEW/'isat_sfm', '--existing-task', '-w', out3/'work',
                       '--steps', 'undistort', '--binary'])
    res = load(out3/'work/result.json')
    record('gui_continue_calibrated_mixed_undistort', r['exit_code'] == 0
           and res['strategy'] == 'calibrated' and res['registered_images'] == 31,
           result=res, config=load(out3/'work/pipeline_config.json'))

    # Read-only queries and dry runs.
    d = E/'data/euroc-v1-01'
    w = E/'runs/euroc-v1-01/calibrated/work'
    qs = {
        'validate': query('isat', ['validate-camera', '--input', d/'images', '--camera', d/'cameras.json']),
        'dataset': query('isat', ['inspect-dataset', '--input', E/'data/tumvi-mixed/images']),
        'work': query('isat', ['inspect-work', '--work', w]),
        'result': query('isat', ['inspect-result', '--work', w, '--images', 'all',
                                 '--limit', '3', '--offset', '2']),
        'flagged': query('isat', ['inspect-result', '--work', E/'runs/tumvi-room1/calibrated/work',
                                  '--images', 'flagged']),
        'project': query('isat_project', ['inspect', '-p', w/'project.iat']),
    }
    dry = E/'supplement/dry-work'
    qs['dry_run'] = query('isat_sfm', ['-i', d/'images', '-w', dry, '--camera', d/'cameras.json',
                                      '--dry-run'])
    qs['cuda_hidden_auto'] = query('isat_sfm', ['-i', d/'images', '-w', dry, '--camera',
                                               d/'cameras.json', '--dry-run'],
                                   extra_env={'CUDA_VISIBLE_DEVICES': ''})
    qs['cuda_hidden_explicit'] = query('isat_sfm', ['-i', d/'images', '-w', dry, '--camera',
                                                   d/'cameras.json', '--geometry-backend',
                                                   'bearing-cuda', '--dry-run'],
                                       extra_env={'CUDA_VISIBLE_DEVICES': ''})
    bad = copy.deepcopy(load(d/'cameras.json'))
    bad['cameras'][0]['width'] += 1
    save(E/'supplement/bad-camera.json', bad)
    qs['bad_resolution'] = query('isat', ['validate-camera', '--input', d/'images', '--camera',
                                         E/'supplement/bad-camera.json'])
    qs['conflict'] = query('isat_sfm', ['-w', w, '--steps', 'undistort',
                                       '--geometry-backend', 'cpu'])
    record('queries', all(qs[k]['exit_code'] == 0 for k in
                          ['validate', 'dataset', 'work', 'result', 'flagged', 'project', 'dry_run'])
           and qs['bad_resolution']['exit_code'] == 2 and qs['conflict']['exit_code'] == 2
           and not dry.exists(), queries=qs)

    # Fisheye output without postprocessing: count points from COLMAP and retain field of view.
    out6 = copy_work(E/'runs/tumvi-room1-wide/calibrated-off', 'fisheye-manifest')
    (out6/'work/result.json').unlink()
    q = query('isat', ['inspect-result', '--work', out6/'work'])
    data = q['events'][0]['data'] if q['events'] else {}
    r = execute(out6, [NEW/'isat_sfm', '-w', out6/'work', '--steps', 'final_refinement',
                       '--refine', 'record', '--ba-threads', '4', '--random-seed', '1'])
    res = load(out6/'work/result.json')
    import struct
    count = struct.unpack('<Q', (out6/'work/incremental_sfm/colmap/sparse/0/points3D.bin')
                          .read_bytes()[:8])[0]
    record('fisheye_manifest_metadata', r['exit_code'] == 0 and res['sparse_points'] == count
           and data.get('sparse_points') == 2345
           and data.get('cameras', [{}])[0].get('final', {}).get('theta_max') is not None
           and res['cameras'][0]['final'].get('theta_max') is not None,
           query=q, result=res, exported_points=count)

    # Cleanup only a copied work directory.
    r = execute(out2, [NEW/'isat_sfm', '-w', out2/'work', '--clean-from', 'sfm',
                       '--steps', 'tracks'], stage='cleanup')
    record('cleanup', r['exit_code'] == 0 and not (out2/'work/incremental_sfm').exists(),
           result=load(out2/'work/result.json'))

if __name__ == '__main__':
    main()
