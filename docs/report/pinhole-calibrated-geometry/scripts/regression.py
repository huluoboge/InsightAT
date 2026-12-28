#!/usr/bin/env python3
import hashlib, shutil
from experiment import *

R = W/'regression'
OLD = P/'baseline-bin'
PREV = P/'bin'

def digest(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()

def compare_geo(a, b):
    result = {}
    for f in ['pairs.json', 'adjacency.json']:
        result[f] = load(a/f) == load(b/f)
    packs_a = sorted(a.glob('*.isat_geopack'))
    packs_b = sorted(b.glob('*.isat_geopack'))
    result['geopack_identical'] = bool(packs_a) and [digest(p) for p in packs_a] == [
        digest(p) for p in packs_b]
    return result

def main():
    R.mkdir(exist_ok=True)
    results = {}
    fish = B/'direct-match-out-20261225/room1-120'
    fp = load(fish/'geo/pairs.json')['pairs'][:200]
    save(R/'fisheye-pairs.json', {'pairs': fp})

    cases = [
        ('pinhole-cpu', P/'euroc-v1-03', 'old-cpu'),
        ('pinhole-cuda', P/'euroc-v1-03', 'old-cuda'),
        ('undistorted-cpu', P/'eth3d-office', 'old-cpu'),
        ('undistorted-cuda', P/'eth3d-office', 'old-cuda'),
        ('fisheye-cpu', None, 'old-cpu'),
    ]
    for case, d, method in cases:
        outputs = {}
        for version, binary in [('before', OLD), ('after', BIN)]:
            out = R/f'{case}-{version}'
            geo = out/'geo'
            geo.mkdir(parents=True, exist_ok=True)
            if d:
                cmd = geometry_cmd(d, geo, method, 16, binary=binary)
                match, images = d/'input/match', d/'input/images_all.json'
            else:
                match, images = fish/'match', fish/'images_all.json'
                cmd = [binary/'isat_geo', '-i', R/'fisheye-pairs.json', '-m', match,
                       '-o', geo, '-l', images, '-t', '4', '--min-inliers', '10',
                       '-j', str(THREADS), '--backend', 'poselib', '--twoview']
            run(out, 'geo', cmd)
            track_bin = PREV if version == 'before' else BIN
            tr = [track_bin/'isat_tracks', '-i', geo/'pairs.json', '-m', match, '-g', geo,
                  '-l', images, '-o', out/'tracks.isat_tracks', '--min-track-length', '2',
                  '--num-threads', str(THREADS)]
            if not d:
                tr += ['--hierarchical-uf']
            run(out, 'tracks', tr)
            outputs[version] = out
        a, b = outputs['before'], outputs['after']
        result = compare_geo(a/'geo', b/'geo')
        for f in ['tracks.isat_tracks', 'tracks.isat_cg']:
            result[f] = digest(a/f) == digest(b/f)
        results[case] = result
        print(case, result, flush=True)

    # The new mode must reject fisheye cameras and missing calibration.
    out = R/'reject-fisheye'
    out.mkdir(exist_ok=True)
    for tool in ['isat_geo', 'isat_geo_cuda']:
        geo = out/tool
        geo.mkdir(exist_ok=True)
        rec = run(out, tool, [BIN/tool, '-i', R/'fisheye-pairs.json', '-m', fish/'match',
                             '-o', geo, '-l', fish/'images_all.json', '--calibrated-pinhole'],
                  check=False)
        results['reject-fisheye-'+tool] = rec['exit_code']
    d = P/'eth3d-office'
    rec = run(out, 'missing-calibration',
              [BIN/'isat_geo', '-i', d/'input/match/pairs_matched.json', '-m', d/'input/match',
               '-o', out, '--calibrated-pinhole'], check=False)
    results['reject-missing-calibration'] = rec['exit_code']

    # Ordinary union-find tracks also support the new switch.
    out = R/'ordinary-tracks'
    out.mkdir(exist_ok=True)
    d = P/'euroc-v1-03'
    geo = W/'euroc-v1-03/new-cuda-16/geo'
    run(out, 'tracks', [BIN/'isat_tracks', '-i', geo/'pairs.json', '-m', d/'input/match',
                        '-g', geo, '-l', d/'input/images_all.json',
                        '-o', out/'tracks.isat_tracks', '--min-track-length', '2',
                        '--num-threads', str(THREADS), '--calibrated-pinhole'])
    results['ordinary-tracks'] = event(out/'tracks.log', 'tracks.build')

    for mode in ['cuda', 'poselib', 'untrusted']:
        out = R/f'pipeline-{mode}'
        work = out/'work'
        if not work.exists():
            work.mkdir(parents=True)
            src = P/'eth3d-office/input'
            for name in ['images_all.json', 'camera_estimate_meta.json', 'project.iat']:
                if (src/name).exists():
                    shutil.copy2(src/name, work/name)
            for name in ['feat', 'feat_retrieval']:
                (work/name).symlink_to(src/name, target_is_directory=True)
            if mode == 'untrusted':
                p = load(work/'images_all.json')
                for c in p['cameras']:
                    c['parameter_source'] = 'exif'
                save(work/'images_all.json', p)
        cmd = [BIN/'isat_sfm', '--existing-task', '-w', work, '--steps', 'match,tracks',
               '--fix-intrinsics', '--io-threads', str(THREADS), '--calibrated-pinhole',
               '--geo-backend', 'poselib' if mode == 'poselib' else 'cuda', '-v']
        rec = run(out, 'pipeline', cmd, check=False)
        log = (out/'pipeline.log').read_text(errors='replace')
        results['pipeline-'+mode] = dict(
            exit_code=rec['exit_code'],
            forwarded_calibrated_commands=sum(
                '--calibrated-pinhole' in line for line in log.splitlines()),
            skipped_focal='Skipping focal-from-geo' in log,
            cameras_unchanged=load(work/'images_all.json')['cameras'] ==
                load(P/'eth3d-office/input/images_all.json')['cameras'],
            tracks_exist=(work/'tracks/tracks.isat_tracks').exists())
    # Retrieval matching on a small subset of EuRoC images.
    out = R/'retrieval'
    work = out/'work'
    if not work.exists():
        (work/'feat').mkdir(parents=True)
        src = P/'euroc-v1-03/input'
        p = load(src/'images_all.json')
        p['images'] = p['images'][:8]
        save(work/'images.json', p)
        for i in range(8):
            f = src/'feat_retrieval'/f'{i}.isat_feat'
            if f.exists():
                (work/'feat'/f.name).symlink_to(f)
    if len(list((work/'feat').iterdir())) == 8:
        rec = run(out, 'retrieval', [
            BIN/'isat_retrieval_match', '-l', work/'images.json', '-f', work/'feat',
            '-w', work/'retrieval', '-o', work/'pairs.json', '--threads', str(THREADS),
            '--calibrated-pinhole', '-v'], check=False)
        log = (out/'retrieval.log').read_text(errors='replace')
        results['retrieval'] = dict(exit_code=rec['exit_code'],
                                    forwarded='--calibrated-pinhole' in log)
    else:
        results['retrieval'] = dict(skipped=True, files=[p.name for p in
                                    (P/'euroc-v1-03/input/feat_retrieval').iterdir()][:5])

    for name, binary in [
        ('unit-pinhole', BIN/'test_calibrated_pinhole_geometry'),
        ('unit-fisheye', B/'InsightAT/build/test_calibrated_fisheye_geometry'),
        ('unit-view-graph', B/'InsightAT/build/test_view_graph_loader'),
        ('unit-final-refinement', PREV/'test_fisheye_final_refinement')]:
        if binary.exists():
            rec = run(R/name, 'test', [binary], check=False)
            results[name] = dict(exit_code=rec['exit_code'], binary=str(binary))
    save(R/'results.json', results)
    print(json.dumps(results, indent=2, ensure_ascii=False), flush=True)

if __name__ == '__main__':
    main()
