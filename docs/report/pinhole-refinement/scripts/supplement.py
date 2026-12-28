#!/usr/bin/env python3
import hashlib, sys
from evaluate import *
from experiment import sfm, NEW, MAIN

def digest(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()

def compare_poses(a, b):
    a, b = Path(a), Path(b)
    if not a.exists() or not b.exists():
        return dict(available=False)
    pa, pb = load(a), load(b)
    qa = {q['image_index']: q for q in pa['poses']}
    qb = {q['image_index']: q for q in pb['poses']}
    common = sorted(set(qa) & set(qb))
    dc = max([float(np.max(np.abs(np.array(qa[i]['C'])-np.array(qb[i]['C'])))) for i in common] or [0.])
    dr = max([float(np.max(np.abs(np.array(qa[i]['R'])-np.array(qb[i]['R'])))) for i in common] or [0.])
    return dict(available=True, registered_before=len(qa), registered_after=len(qb),
                same_images=set(qa) == set(qb), max_center_difference=dc,
                max_rotation_difference=dr, cameras_equal=pa['cameras'] == pb['cameras'])

def regressions():
    root = W/'regression'
    result = {}
    d = W/'eth3d-office'
    r = sfm(d, 'A-new', 'A-tracks', d/'input/geo', [], binary=BIN, group='regression')
    result['default_pinhole'] = compare_poses(d/'runs/A/sfm/poses.json',
                                               d/'regression/A-new/sfm/poses.json')

    inp = d/'input'
    out = root/'pinhole-tracks'
    out.mkdir(parents=True, exist_ok=True)
    run(out, 'tracks', [BIN/'isat_tracks', '-i', inp/'geo/pairs.json', '-m', inp/'match',
        '-g', inp/'geo', '-l', inp/'images_all.json', '-o', out/'tracks.isat_tracks',
        '--min-track-length', '2', '--num-threads', THREADS, '-v'])
    result['default_pinhole_tracks'] = {
        ext: digest(out/f'tracks.{ext}') == digest(d/f'runs/A-tracks/tracks.{ext}')
        for ext in ['isat_tracks', 'isat_cg']}

    fish = B/'direct-match-out-20261225/room1-120'
    geo = fish/'geo'
    for label, binary in [('old', BASE), ('new', BIN)]:
        out = root/f'fisheye-{label}-tracks'
        out.mkdir(parents=True, exist_ok=True)
        run(out, 'tracks', [binary/'isat_tracks', '-i', geo/'pairs.json', '-m', fish/'match',
            '-g', geo, '-l', fish/'images_all.json', '-o', out/'tracks.isat_tracks',
            '--min-track-length', '2', '--num-threads', THREADS, '--hierarchical-uf', '-v'])
    result['fisheye_tracks'] = {
        ext: digest(root/f'fisheye-old-tracks/tracks.{ext}') ==
             digest(root/f'fisheye-new-tracks/tracks.{ext}')
        for ext in ['isat_tracks', 'isat_cg']}

    for mode, extra in [
        ('incremental', []),
        ('final', ['--final-reregistration', 'on', '--high-precision-refinement', 'on'])]:
        for label, binary in [('old', BASE), ('new', BIN)]:
            out = root/f'fisheye-{label}-{mode}'
            (out/'sfm').mkdir(parents=True, exist_ok=True)
            cmd = [binary/'isat_incremental_sfm', '-t', fish/'room.isat_tracks',
                   '-p', fish/'images_all.json', '-m', geo/'pairs.json', '-g', geo,
                   '-f', fish/'feat', '-o', out/'sfm', '--fix-intrinsics',
                   '--ba-threads', THREADS, '--random-seed', '1',
                   '--track-mode', 'prebuilt', '--logical-tracks', '-v'] + extra
            run(out, 'sfm', cmd, check=False)
        result[f'fisheye_{mode}'] = compare_poses(
            root/f'fisheye-old-{mode}/sfm/poses.json',
            root/f'fisheye-new-{mode}/sfm/poses.json')

    # The default pinhole entry point must still reject final refinement.
    r = sfm(d, 'pinhole-final-disabled', 'A-tracks', d/'input/geo',
            ['--final-reregistration', 'on'], binary=BIN, group='regression')
    result['pinhole_final_without_switch'] = dict(exit_code=r['exit_code'])
    r = sfm(d, 'pinhole-incremental-mode', 'B-tracks', d/'runs/geo-cpu',
            ['--track-mode', 'incremental', '--pinhole-direct-match'],
            binary=BIN, group='regression')
    result['pinhole_switch_with_incremental_mode'] = dict(exit_code=r['exit_code'])

    out = root/'fisheye-wrong-switch'
    (out/'sfm').mkdir(parents=True, exist_ok=True)
    r = run(out, 'sfm', [BIN/'isat_incremental_sfm', '-t', fish/'room.isat_tracks',
            '-p', fish/'images_all.json', '-m', geo/'pairs.json', '-g', geo,
            '-o', out/'sfm', '--fix-intrinsics', '--pinhole-direct-match',
            '--ba-threads', THREADS], check=False)
    result['fisheye_with_pinhole_switch'] = dict(exit_code=r['exit_code'])

    for name, binary in [('old', B/'InsightAT/build'), ('new', BIN)]:
        out = root/f'unit-{name}'
        r = run(out, 'test', [binary/'test_fisheye_final_refinement'], check=False)
        result[f'unit_{name}'] = dict(exit_code=r['exit_code'])
    save(root/'results.json', result)
    print(json.dumps(result, indent=2), flush=True)

def supplementary():
    result = {}
    for name in MAIN:
        d = W/name
        cp = d/'runs/checkpoint'
        if not cp.exists():
            continue
        geo = d/'runs/geo-cpu'
        r = {}
        sfm(d, 'record', 'B-tracks', geo,
            NEW+['--final-refinement-resume', cp, '--final-reregistration', 'record'],
            group='supplement')
        p = d/'supplement/record/sfm/final_refinement/report.json'
        if p.exists():
            det = load(p).get('detection_initial', {})
            r['detection'] = det

        # Existing alternative threshold schedule, without changing acceptance rules.
        sfm(d, 'schedule-4px', 'B-tracks', geo,
            NEW+['--final-refinement-resume', cp, '--final-reregistration', 'on',
                 '--high-precision-refinement', 'on', '--refinement-schedule', '4px'],
            group='supplement')
        r['schedule-4px'] = evaluate_run(d, d/'supplement/schedule-4px')

        # New strategy on the default CUDA geometry, followed by both final stages.
        sfm(d, 'G-final', 'G-tracks', d/'input/geo',
            NEW+['--final-reregistration', 'on', '--high-precision-refinement', 'on'],
            group='supplement')
        r['G-final'] = evaluate_run(d, d/'supplement/G-final')
        result[name] = r
        save(W/'supplement-results.json', result)

    # Repeat main incremental runs and run the combined method end to end.
    for name in ['eth3d-office', 'euroc-v1-01']:
        d = W/name
        for seed in [1, 2]:
            group = f'repeat-seed-{seed}'
            sfm(d, 'A', 'A-tracks', d/'input/geo', [], binary=BASE, seed=seed, group=group)
            sfm(d, 'B', 'B-tracks', d/'runs/geo-cpu', NEW, seed=seed, group=group)
            sfm(d, 'E', 'B-tracks', d/'runs/geo-cpu',
                NEW+['--final-reregistration', 'on', '--high-precision-refinement', 'on'],
                seed=seed, group=group)
            result.setdefault(name, {})[group] = {
                g: evaluate_run(d, d/group/g) for g in ['A', 'B', 'E']}
            save(W/'supplement-results.json', result)

    # Distortion control: same EuRoC images and known pinhole intrinsics, distortion set to zero.
    for name in ['euroc-v1-01', 'euroc-v1-03']:
        d = W/name
        inp = d/'input'
        out = d/'supplement/no-distortion'
        out.mkdir(parents=True, exist_ok=True)
        p = load(inp/'images_all.json')
        for c in p['cameras']:
            for k in ['k1', 'k2', 'k3', 'k4', 'p1', 'p2']:
                c[k] = 0.
        save(out/'images_all.json', p)
        geo = out/'geo'
        geo.mkdir(exist_ok=True)
        run(out, 'geo', [BASE/'isat_geo', '-i', inp/'match/pairs_matched.json',
            '-m', inp/'match', '-o', geo, '-l', out/'images_all.json', '-t', '16',
            '--min-inliers', '10', '-j', THREADS, '--backend', 'poselib',
            '--estimate-h', '--twoview', '-v'])
        run(out, 'tracks', [BIN/'isat_tracks', '-i', geo/'pairs.json', '-m', inp/'match',
            '-g', geo, '-l', out/'images_all.json', '-o', out/'tracks.isat_tracks',
            '--min-track-length', '2', '--num-threads', THREADS,
            '--hierarchical-uf', '--pinhole-direct-match', '-v'])
        (out/'sfm').mkdir(exist_ok=True)
        run(out, 'sfm', [BIN/'isat_incremental_sfm', '-t', out/'tracks.isat_tracks',
            '-p', out/'images_all.json', '-m', geo/'pairs.json', '-g', geo,
            '-f', inp/'feat', '-o', out/'sfm', '--fix-intrinsics', '--ba-threads', THREADS,
            '--random-seed', '1', '-v']+NEW, check=False)
        if (out/'sfm/poses.json').exists():
            pp, poses = read_poses(out/'sfm', d)
            result.setdefault(name, {})['no-distortion'] = dict(
                registered=len(poses),
                accuracy=compact(align(poses, load(d/'evaluation/ground_truth.json'))),
                structure=structure(out/'sfm', pp, poses, d),
                process=load(out/'sfm.json'))
        save(W/'supplement-results.json', result)
    print('SUPPLEMENT DONE', flush=True)

if __name__ == '__main__':
    if sys.argv[1] == 'regression':
        regressions()
    else:
        supplementary()
