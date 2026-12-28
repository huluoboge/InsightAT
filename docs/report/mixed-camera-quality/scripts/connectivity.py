#!/usr/bin/env python3
"""Count connections between the nine frames missing in the historical mixed run and the rest."""
from collections import Counter, defaultdict
import numpy as np
from common import *

MISSING = {25, 26, 30, 31, 34, 35, 36, 37, 38}


def main():
    targets = {
        'historical-fixed': F / 'runs/tumvi-mixed/fixed--calibrated/work',
        'historical-fixed-cpu': F / 'runs/tumvi-mixed/fixed--calibrated-cpu/work',
    }
    for p in sorted((E / 'runs').glob('*/run.json')):
        if (p.parent / 'work/geo').exists():
            targets[p.parent.name] = p.parent / 'work'
    out = {}
    for name, path in targets.items():
        w = Work(path)
        geo = w.geometry()
        groups = defaultdict(Counter)
        kinds = defaultdict(Counter)
        features = defaultdict(list)
        for i in w.names:
            features[w.kind[i]].append(len(w.feature(i)['keypoints']))
        for (i, j), m in w.matches().items():
            a, b = w.time[i] in MISSING, w.time[j] in MISSING
            g = 'within_missing' if a and b else 'bridge' if a != b else 'within_registered'
            n = len(m['indices'])
            mask = geo.get((i, j), {}).get('E_inliers', np.zeros(n))
            for c in (groups[g], kinds[w.pair_kind(i, j)]):
                c['pairs'] += 1
                c['matches'] += n
                c['inliers'] += int(np.asarray(mask, bool).sum())
                c['verified_pairs'] += int(np.asarray(mask, bool).sum() > 0)
        out[name] = dict(groups={k: dict(v) for k, v in groups.items()},
                         kinds={k: dict(v) for k, v in kinds.items()},
                         features={k: dict(mean=float(np.mean(v)), total=int(np.sum(v)))
                                   for k, v in features.items()})
        print(name, out[name]['groups'])
    save(E / 'analysis/connectivity.json', out)


if __name__ == '__main__':
    main()
