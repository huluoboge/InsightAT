from evaluate import *

def transformed_errors(poses, gt, subset):
    a = align(poses, gt, subset)
    s = a['sim3']
    R, t = np.array(s['R']), np.array(s['t'])
    return {n: float(np.linalg.norm(s['scale']*R@poses[n]['C']+t-np.array(gt[n]['C']))*1000)
            for n in sorted(set(poses)&set(gt))}

def main():
    out = {}
    d = W/'euroc-v1-03'
    gt = load(d/'evaluation/ground_truth.json')
    imgs = load(d/'input/images_all.json')['images']
    idx = {Path(im['path']).name: im['image_index'] for im in imgs}
    P = {g: read_poses(d/f'runs/{g}/sfm', d)[1] for g in GROUPS}
    ref = align(P['E'], gt)
    # Identify divergent cameras by comparing each reconstruction with the corrected one
    # after a similarity fit that iteratively removes large residuals.
    for g in ['B', 'H']:
        reference = {n: dict(C=np.array(gt[n]['C']), R=np.array(gt[n]['R'])) for n in gt}
        # Use camera orientations to initialize a robust estimate.
        rng = np.random.default_rng(1)
        names = sorted(set(P[g]) & set(gt))
        best = None
        for _ in range(500):
            sample = list(rng.choice(names, 4, replace=False))
            a = align(P[g], gt, sample)
            if a is None or a['sim3']['scale'] <= 0:
                continue
            s = a['sim3']
            R, t = np.array(s['R']), np.array(s['t'])
            X = np.array([P[g][n]['C'] for n in names])
            Y = np.array([gt[n]['C'] for n in names])
            e = np.linalg.norm(s['scale']*X@R.T+t-Y, axis=1)*1000
            score = int(np.sum(e < 100))
            if best is None or score > best[0]:
                best = (score, [n for n, x in zip(names, e) if x < 100])
        sub = best[1]
        for _ in range(5):
            e = transformed_errors(P[g], gt, sub)
            sub = [n for n, x in e.items() if x <= 100]
        e = transformed_errors(P[g], gt, sub)
        a = align(P[g], gt, sub)
        out[g] = dict(inlier_count=len(sub), inlier_accuracy=compact(a),
                      outliers=[dict(image_index=idx[n], name=n, position_mm=e[n],
                                     rotation_deg=None) for n in sorted(e, key=lambda n: idx[n])
                                if n not in sub])
        for o in out[g]['outliers']:
            o.pop('rotation_deg')
            for h in ['A', 'C', 'E', 'G']:
                if o['name'] in P[h]:
                    hh = load(d/'evaluation/results.json')['runs'][h]['accuracy']['per_image']
                    o[h+'_position_mm'] = hh[o['name']]['position_mm']
    corrected = []
    for i in [59, 73, 93, 95, 112]:
        n = next(k for k, v in idx.items() if v == i)
        row = dict(image_index=i, name=n, has_ground_truth=n in gt)
        for g in ['A', 'C', 'E', 'G']:
            pp = load(d/'evaluation/results.json')['runs'][g]['accuracy']['per_image']
            if n in pp:
                row[g] = dict(position_mm=pp[n]['position_mm'], rotation_deg=pp[n]['rotation_deg'])
        corrected.append(row)
    out['marked_images'] = corrected

    relative = {}
    for name in MAIN:
        d = W/name
        gt = load(d/'evaluation/ground_truth.json')
        if not name.startswith('euroc'):
            continue
        relative[name] = {}
        names = sorted(gt)
        for g in ['A', 'B', 'E', 'G']:
            p = read_poses(d/f'runs/{g}/sfm', d)[1]
            errs = []
            for x, y in zip(names, names[1:]):
                if x in p and y in p:
                    Re = p[y]['R'] @ p[x]['R'].T
                    Rg = np.array(gt[y]['R']) @ np.array(gt[x]['R']).T
                    errs.append(float(np.degrees(Rotation.from_matrix(Re @ Rg.T).magnitude())))
            relative[name][g] = stats(errs)
    out['euroc_consecutive_relative_rotation_deg'] = relative
    save(W/'analysis.json', out)
    print(json.dumps(out, indent=1))

if __name__ == '__main__':
    main()
