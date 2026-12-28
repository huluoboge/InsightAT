#!/usr/bin/env python3
import hashlib
import shutil
from experiment import *

R = W/'regression'
OLD = B/'pinhole-calibrated-20261227/bin'

def digest(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()

def compare_geo(a, b):
    result = {f: load(a/f) == load(b/f) for f in ['pairs.json', 'adjacency.json']}
    pa, pb = sorted(a.glob('*.isat_geopack')), sorted(b.glob('*.isat_geopack'))
    result['geopack_identical'] = bool(pa) and [digest(p) for p in pa] == [digest(p) for p in pb]
    return result

def main():
    R.mkdir(exist_ok=True)
    results = {'compatibility': {}, 'validation': {}, 'pipeline': {}, 'unit': {}}
    cases = [
        ('pinhole-default-cpu', 'euroc-v1-03', 'default-cpu', []),
        ('pinhole-default-cuda', 'euroc-v1-03', 'cuda', []),
        ('pinhole-calibrated-cpu', 'euroc-v1-03', 'cpu', []),
        ('pinhole-calibrated-cuda', 'euroc-v1-03', 'cuda', ['--calibrated-pinhole']),
        ('fisheye-default-cpu', 'tumvi-room1', 'cpu', []),
        ('fisheye-default-cuda', 'tumvi-room1', 'cuda', []),
        ('fisheye-wide-cpu', 'tumvi-room1-wide', 'cpu', []),
    ]
    for case, name, method, extra in cases:
        outputs = {}
        for version, binary in [('before', OLD), ('after', BIN)]:
            out = R/f'{case}-{version}'
            geo = out/'geo'
            geo.mkdir(parents=True, exist_ok=True)
            run(out, 'geo', geometry_cmd(name, geo, method, 4, binary)+extra)
            run(out, 'tracks', tracks_cmd(name, out, method, binary)+extra)
            outputs[version] = out
        a, b = outputs['before'], outputs['after']
        result = compare_geo(a/'geo', b/'geo')
        for f in ['tracks.isat_tracks', 'tracks.isat_cg']:
            result[f] = digest(a/f) == digest(b/f)
        results['compatibility'][case] = result
        print(case, result, flush=True)

    # Undistorted pinhole camera from ETH3D.
    src = B/'pinhole-eval-20261227/eth3d-office/input'
    for backend in ['cpu', 'cuda']:
        outputs = {}
        for version, binary in [('before', OLD), ('after', BIN)]:
            out = R/f'undistorted-{backend}-{version}'
            geo = out/'geo'
            geo.mkdir(parents=True, exist_ok=True)
            cmd = [binary/('isat_geo_cuda' if backend == 'cuda' else 'isat_geo'),
                   '-i', src/'match/pairs_matched.json', '-m', src/'match', '-o', geo,
                   '-l', src/'images_all.json', '-t', '4', '--min-inliers', '10',
                   '-j', str(THREADS)]
            if backend == 'cpu':
                cmd += ['--backend', 'poselib', '--estimate-h', '--twoview']
            run(out, 'geo', cmd)
            outputs[version] = out
        result = compare_geo(outputs['before']/'geo', outputs['after']/'geo')
        results['compatibility'][f'undistorted-{backend}'] = result

    name = 'tumvi-room1-wide'
    inp = W/name/'input'
    pairs = load(inp/'match/pairs_matched.json')['pairs'][:20]
    save(R/'small-pairs.json', {'pairs': pairs})
    base = [BIN/'isat_geo_cuda', '-i', R/'small-pairs.json', '-m', inp/'match',
            '-t', '4', '--min-inliers', '10', '-j', str(THREADS), '--bearing-cuda']

    out = R/'individual'
    run(out, 'both', base+['-o', out/'both', '-l', inp/'images_all.json',
                          '--output-format', 'both'])
    run(out, 'repeat', base+['-o', out/'repeat', '-l', inp/'images_all.json',
                            '--output-format', 'both', '--batch', '3'])
    results['validation']['output_formats_and_batches'] = dict(
        pairs_equal=load(out/'both/pairs.json') == load(out/'repeat/pairs.json'),
        adjacency_equal=load(out/'both/adjacency.json') == load(out/'repeat/adjacency.json'),
        individual_files=len(list((out/'both').glob('*.isat_geo'))),
        individual_identical=[digest(p) for p in sorted((out/'both').glob('*.isat_geo'))] ==
                             [digest(p) for p in sorted((out/'repeat').glob('*.isat_geo'))])

    spherical = load(inp/'images_all.json')
    spherical['cameras'][0].update(camera_model='equirectangular', width=1024, height=512,
                                   k1=0, k2=0, k3=0, k4=0, p1=0, p2=0)
    save(R/'spherical.json', spherical)
    for label, extra in [
        ('missing-calibration', []),
        ('conflicting-options', ['-l', W/'euroc-v1-03/input/images_all.json', '--calibrated-pinhole']),
        ('unsupported-camera', ['-l', R/'spherical.json']),
        ('invalid-threshold', ['-l', inp/'images_all.json', '-t', '0']),
    ]:
        out = R/('reject-'+label)
        rec = run(out, 'geo', base+['-o', out/'geo']+extra, check=False)
        results['validation'][label] = dict(exit_code=rec['exit_code'],
                                            rejected=rec['exit_code'] != 0)

    for label, src in [
        ('pinhole', B/'pinhole-eval-20261227/eth3d-office/input'),
        ('fisheye', B/'fisheye-generalization-20261227/room4/input'),
    ]:
        # Use the small ETH3D project and a reduced fisheye project.
        out = R/f'pipeline-{label}'
        work = out/'work'
        if not work.exists():
            work.mkdir(parents=True)
            for f in ['images_all.json', 'camera_estimate_meta.json', 'project.iat', 'K.json']:
                if (src/f).exists():
                    shutil.copy2(src/f, work/f)
            if label == 'pinhole':
                for f in ['feat', 'feat_retrieval']:
                    (work/f).symlink_to(src/f, target_is_directory=True)
            else:
                p = load(W/'tumvi-room4-wide/input/images_all.json')
                p['images'] = p['images'][:12]
                save(work/'images_all.json', p)
                for f in ['feat', 'feat_retrieval']:
                    (work/f).mkdir()
                    selected = load(W/'tumvi-room4-wide/dataset.json')['selected_original_indices']
                    for i in range(12):
                        source = src/f/f'{selected[i]}.isat_feat'
                        if source.exists():
                            (work/f/f'{i}.isat_feat').symlink_to(source)
        cmd = [BIN/'isat_sfm', '--existing-task', '-w', work, '--steps', 'match,tracks',
               '--fix-intrinsics', '--io-threads', str(THREADS), '--bearing-cuda',
               '--geo-backend', 'cuda', '-v']
        rec = run(out, 'pipeline', cmd, check=False)
        log = (out/'pipeline.log').read_text(errors='replace')
        commands = [line for line in log.splitlines() if 'RUN:' in line]
        results['pipeline'][label] = dict(
            exit_code=rec['exit_code'], commands=commands,
            forwarded=sum('--bearing-cuda' in line for line in commands),
            tracks_exist=(work/'tracks/tracks.isat_tracks').exists())

    for label, binary in [
        ('bearing-cuda', BIN/'test_cuda_bearing_ransac'),
        ('calibrated-pinhole', BIN/'test_calibrated_pinhole_geometry'),
        ('original-cuda', B/'InsightAT/build/test_cuda_geo_ransac'),
        ('fisheye', B/'InsightAT/build/test_calibrated_fisheye_geometry'),
        ('camera', B/'InsightAT/build/test_camera_utils'),
        ('view-graph', B/'InsightAT/build/test_view_graph_loader'),
        ('fisheye-triangulation', B/'InsightAT/build/test_incremental_triangulation_fisheye'),
    ]:
        rec = run(R/('unit-'+label), 'test', [binary], check=False)
        results['unit'][label] = dict(exit_code=rec['exit_code'], binary=str(binary))
    save(R/'results.json', results)
    print(json.dumps(results, indent=2, ensure_ascii=False), flush=True)

if __name__ == '__main__':
    main()
