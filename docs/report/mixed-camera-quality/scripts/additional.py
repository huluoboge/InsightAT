#!/usr/bin/env python3
import copy, subprocess
import cv2
import numpy as np
from run_experiments import *
import incremental


def wide_pool():
    pool = E / 'pool-wide'
    if (pool / 'done').exists():
        return
    (pool / 'pinhole').mkdir(parents=True, exist_ok=True)
    (pool / 'pinhole-feat').mkdir(exist_ok=True)
    for k in ['fisheye', 'fisheye-feat']:
        if not (pool / k).exists():
            (pool / k).symlink_to(E / 'pool' / k, target_is_directory=True)
    cams = load(P / 'data/tumvi-mixed/cameras.json')['cameras']
    pin = copy.deepcopy(cams[1])
    pin['fx'] = pin['fy'] = 220.
    uv = render(pin)
    meta = load(P / 'data/tumvi-mixed/dataset.json')['mapping']
    names = sorted(meta)
    project = copy.deepcopy(load(F / 'features/tumvi-mixed/images_all.json'))
    project['cameras'] = [copy.deepcopy(project['cameras'][1])]
    project['cameras'][0]['fx'] = project['cameras'][0]['fy'] = 220.
    project['images'] = []
    for i, n in enumerate(names):
        im = cv2.imread(meta[n]['source'], cv2.IMREAD_UNCHANGED)
        out = cv2.remap(im, uv[:, :, 0].astype(np.float32), uv[:, :, 1].astype(np.float32),
                        cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT)
        dst = pool / 'pinhole' / n
        cv2.imwrite(str(dst), out)
        project['images'].append(dict(camera_id=1, camera_index=0, id=i + 1, image_index=i,
                                      path=str(dst)))
    save(pool / 'images_all.json', project)
    args = list(load(F / 'runs/tumvi-mixed/fixed--calibrated/feature-reuse.json')['arguments'])
    for key, value in [('-i', pool / 'images_all.json'), ('--image-list', pool / 'images_all.json'),
                       ('-o', pool / 'extracted')]:
        args[args.index(key) + 1] = str(value)
    with open(pool / 'extract.log', 'w') as log:
        subprocess.run([str(R / 'build/isat_extract'), *args], env=env(), cwd=E,
                       stdout=log, stderr=subprocess.STDOUT, check=True)
    for i, n in enumerate(names):
        shutil.copy2(pool / 'extracted' / f'{i}.isat_feat', pool / 'pinhole-feat' / (n + '.isat_feat'))
    save(pool / 'cameras.json', dict(schema_version=1, cameras=[cams[0], pin]))
    (pool / 'done').write_text('done\n')


if __name__ == '__main__':
    H = F / 'runs/tumvi-mixed/fixed--calibrated/work'
    relaxed = {'--init-min-inliers': 60, '--init-max-forward-motion': .99,
               '--init-min-angle-deg': 2, '--init-min-median-angle-deg': 10}
    incremental.run('late-init-relaxed', H, dict(relaxed, **{'--initial-pair': '2,27'}))
    incremental.run('late-pinhole-init-relaxed', H, dict(relaxed, **{'--initial-pair': '34,26'}))
    incremental.run('threshold-25', H, {'--resection-min-inliers': 25})
    incremental.run('full-ba-threshold-20', H,
                    {'--skip-2degree-tracks': 0, '--ba-grid-subset': 0, '--resection-min-inliers': 20})

    run('mixed-chrono', 'mixed-chrono')
    run('mixed-chrono-swapped', 'mixed-chrono-swapped')
    run('mixed-pinhole-10', 'mixed-pinhole-10')
    run('mixed-pinhole-30', 'mixed-pinhole-30')
    run('mixed-cpu', 'mixed', ['--geometry-backend', 'cpu'])
    run('mixed-geo4', 'mixed', ['--geo-thresh-f', '4'])
    run('mixed-match8', 'mixed', ['--cascade-gpu-min-output-matches', '8', '--geo-min-inliers', '8'])
    run('pinhole-cpu', 'pinhole', ['--geometry-backend', 'cpu'])
    wide_pool()
    cams = load(E / 'pool-wide/cameras.json')['cameras']
    run('mixed-wide-pinhole', 'mixed', pool='pool-wide', camera_override=cams)
    run('pinhole-wide', 'pinhole', pool='pool-wide', camera_override=cams)
