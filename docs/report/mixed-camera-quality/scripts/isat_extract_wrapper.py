#!/home/recon/miniconda3/envs/py39/bin/python3
import json, os, shutil, sys
from pathlib import Path
args = sys.argv[1:]
def opt(name):
    return args[args.index(name) + 1]
current = json.loads(Path(opt('-i')).read_text())
pool = Path(os.environ['ISAT_FEATURE_POOL'])
out = Path(opt('-o'))
out.mkdir(parents=True, exist_ok=True)
for im in current['images']:
    p = Path(im['path'])
    shutil.copy2(pool / (p.parent.name + '-feat') / (p.name + '.isat_feat'),
                 out / (str(im['image_index']) + '.isat_feat'))
meta = dict(images=[dict(image_index=im['image_index'], low_peak_matching=True)
                    for im in current['images']],
            min_matching_features_for_full_peak=10000,
            schema='insightat_matching_extract_meta_v1')
(out / 'matching_extract_meta.json').write_text(json.dumps(meta, indent=2))
