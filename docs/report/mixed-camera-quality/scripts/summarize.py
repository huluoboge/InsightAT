#!/usr/bin/env python3
"""Collect run-level results and compare accuracy on identical image sets."""
import csv
from collections import Counter
import numpy as np
from common import *

GT = load(P / 'data/tumvi-mixed/evaluation/ground_truth.json')


def targets():
    out = {
        'historical-before': ('historical', F / 'runs/tumvi-mixed/before--calibrated/work', None),
        'historical-fixed': ('historical', F / 'runs/tumvi-mixed/fixed--calibrated/work', None),
        'historical-fixed-cpu': ('historical', F / 'runs/tumvi-mixed/fixed--calibrated-cpu/work', None),
    }
    for group in ['runs', 'incremental']:
        for p in sorted((E / group).glob('*/run.json')):
            name = p.parent.name
            if group == 'incremental':
                name = 'ablation-' + name
            out[name] = (group, p.parent / 'work', load(p))
    return out


def rmse(a):
    return a['position_mm']['rmse'] if a else None


def main():
    ts = targets()
    base = Work(ts['historical-fixed'][1])
    reference = set(base.poses())
    pure = Work(E / 'runs/pinhole/work')
    common30 = set(pure.poses())
    out = dict(reference_images=sorted(reference), common_images=sorted(common30), runs={})
    per_image = []
    for name, (group, path, rec) in ts.items():
        w = Work(path)
        r = dict(group=group, path=str(path))
        if rec:
            r.update({k: rec.get(k) for k in ['command', 'exit_code', 'wall_s', 'peak_rss_mib',
                                              'seed', 'kind', 'shared_features_verified']})
        ps = w.poses()
        if not ps:
            log = path.parent / 'log.txt'
            if log.exists():
                r['failure'] = [line.split('] ', 1)[-1] for line in log.read_text(errors='replace').splitlines()
                                if 'REJECTED' in line or 'only ' in line and 'triangulated' in line
                                or line.startswith('E')]
            out['runs'][name] = r
            continue
        p = load(path / 'incremental_sfm/poses.json')
        a = ev.align(ps, GT)
        before = w.poses(True) if (path / 'incremental_sfm/final_refinement/checkpoint/checkpoint.json').exists() else {}
        cfg = load(path / 'incremental_sfm/run_config.json')
        r.update(
            registered=len(ps), registered_before=len(before),
            registered_by_camera={k: [sum(w.kind[i] == k and n in ps for i, n in w.names.items()),
                                      sum(w.kind[i] == k for i in w.names)] for k in ['F', 'P']},
            unregistered=[w.label(i) for i in sorted(w.names, key=lambda x: w.time[x])
                          if w.names[i] not in ps],
            accuracy=ev.compact(a),
            before_accuracy=ev.compact(ev.align(before, GT)) if before else None,
            structure=ev.structure(path / 'incremental_sfm', p, ps),
            initial_pair=cfg.get('initial_pair'),
            initial_pair_time=[w.label(i) for i in cfg.get('initial_pair', [])],
            incremental_command=cfg.get('command'))
        for key, subset in [('common30', common30), ('reference31', reference)]:
            present = set(ps) & subset
            r[key] = dict(count=len(present), complete=present == subset,
                          rmse_mm=rmse(ev.align(ps, GT, present)))
        added = sorted(set(ps) - reference)
        r['added_relative_to_historical'] = {
            w.label(w.ids[n]): dict(position_mm=a['per_image'][n]['position_mm'],
                                    rotation_deg=a['per_image'][n]['rotation_deg']) for n in added}
        r['lost_relative_to_historical'] = [w.label(w.ids[n]) for n in sorted(reference - set(ps))]

        cameras = load(path / 'pipeline_config.json')
        cams = (cameras.get('effective_camera_document') or cameras['camera_document'])['cameras']
        unchanged = True
        mapping_ok = True
        for i, n in w.names.items():
            if n not in ps:
                continue
            c = p['cameras'][ps[n]['camera_index']]
            expected = w.cams[i]
            for k, v in expected.items():
                if k == 'theta_max' and k not in c:
                    continue
                if c.get(k, 'brown' if k == 'camera_model' else None) != v:
                    if k == 'camera_model':
                        mapping_ok = False
                    unchanged = False
        r['final_intrinsics_match_input'] = bool(unchanged and mapping_ok)

        if (path / 'result.json').exists():
            res = load(path / 'result.json')
            r['result'] = {k: res.get(k) for k in ['status', 'warnings'] if k in res}
        seeds = []
        for s in sorted((path / 'seed_eval_all').glob('*/summary.json')):
            j = load(s)
            seeds.append(dict(directory=s.parent.name, strategy=j.get('strategy'),
                              metrics=j.get('metrics')))
        if seeds:
            r['seed_evaluation'] = seeds
        rp = path / 'incremental_sfm/final_refinement/report.json'
        if rp.exists():
            rep = load(rp)
            r['postprocessing'] = {k: rep.get(k) for k in [
                'high_precision_rounds', 'newly_registered', 'total_seconds', 'filtering',
                'reregistration_acceptance'] if k in rep}
        out['runs'][name] = r
        for i in sorted(w.names, key=lambda x: w.time[x]):
            n = w.names[i]
            e = a['per_image'].get(n)
            per_image.append(dict(run=name, time=w.time[i], image_index=i, image=n,
                                  camera=w.kind[i], registered=int(n in ps),
                                  position_mm=round(e['position_mm'], 4) if e else '',
                                  rotation_deg=round(e['rotation_deg'], 5) if e else ''))

    # Motion between consecutive sampled frames, for evaluation only.
    motion = []
    names = base.time_names
    for t in range(1, len(names)):
        a, b = GT[names[t - 1]], GT[names[t]]
        Ra, Rb = np.array(a['R']).reshape(3, 3), np.array(b['R']).reshape(3, 3)
        motion.append(dict(time=t,
                           dt_s=(int(Path(names[t]).stem) - int(Path(names[t - 1]).stem)) / 1e9,
                           translation_m=float(np.linalg.norm(np.array(b['C']) - np.array(a['C']))),
                           rotation_deg=float(np.degrees(np.arccos(np.clip(
                               (np.trace(Rb @ Ra.T) - 1) / 2, -1, 1))))))
    out['motion'] = motion
    save(E / 'analysis/summary.json', out)
    with open(E / 'analysis/per_image.csv', 'w', newline='') as f:
        wr = csv.DictWriter(f, fieldnames=list(per_image[0]), lineterminator='\n')
        wr.writeheader()
        wr.writerows(per_image)

    def fmt(x):
        return '—' if x is None else f'{x:.3f}'
    for n, r in out['runs'].items():
        if 'registered' not in r:
            print(n, 'FAILED', r.get('failure'))
            continue
        s = r['structure'] or {}
        print(n, r['registered'], r['registered_by_camera'], 'init', r['initial_pair_time'],
              'rmse', fmt(rmse(r['before_accuracy'])), '->', fmt(rmse(r['accuracy'])),
              'common30', r['common30'], 'ref31', r['reference31'],
              'rot', fmt(r['accuracy']['rotation_deg']['median']),
              'pts', s.get('points'), s.get('observations'),
              'K', r['final_intrinsics_match_input'], 'dir', s.get('inconsistent_direction'),
              'missing', ','.join(r['unregistered']))


if __name__ == '__main__':
    main()
