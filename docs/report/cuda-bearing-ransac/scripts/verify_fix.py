#!/usr/bin/env python3
import summarize as s
from experiment import *

results = {}
for name in ['euroc-v1-03', 'tumvi-room1-rear']:
    for threshold in [16, 4]:
        out = W/'fix-verification'/name/f'bearing-cuda-{threshold}'
        (out/'geo').mkdir(parents=True, exist_ok=True)
        run(out, 'geo', geometry_cmd(name, out/'geo', 'bearing-cuda', threshold))
        before = s.read_geo(W/name/f'bearing-cuda-{threshold}'/'geo')
        after = s.read_geo(out/'geo')
        same = set(before) == set(after)
        metadata_ok = True
        for key in set(before) & set(after):
            a, b = before[key], after[key]
            if set(a) != set(b):
                same = False
                continue
            for field in a:
                if field == 'meta_json':
                    ma = json.loads(bytes(a[field]).decode())
                    mb = json.loads(bytes(b[field]).decode())
                    ea, eb = ma['geometry']['E'], mb['geometry']['E']
                    ea.pop('calibrated_pinhole', None)
                    metadata_ok &= 'calibrated_pinhole' not in eb and eb.get('bearing_cuda') is True
                    same &= ma == mb
                else:
                    same &= bool(s.np.array_equal(a[field], b[field], equal_nan=True)) if a[field].dtype.kind == 'f' else bool(s.np.array_equal(a[field], b[field]))
        results[f'{name}/{threshold}'] = dict(
            pairs=len(after), geometry_identical=bool(same), metadata_corrected=bool(metadata_ok),
            admitted_pairs_identical=load(W/name/f'bearing-cuda-{threshold}'/'geo/pairs.json') ==
                                     load(out/'geo/pairs.json'))

out = W/'fix-verification'/'original-cuda'
(out/'geo').mkdir(parents=True, exist_ok=True)
run(out, 'geo', geometry_cmd('tumvi-room1-rear', out/'geo', 'cuda', 4))
from regression import compare_geo
results['original-cuda'] = compare_geo(W/'tumvi-room1-rear/cuda-4/geo', out/'geo')
save(W/'fix-verification/results.json', results)
print(json.dumps(results, indent=2))
