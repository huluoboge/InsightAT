#!/usr/bin/env python3
import sys, csv, hashlib
from concurrent.futures import ThreadPoolExecutor
import cv2
import numpy as np
import yaml
from scipy.spatial.transform import Rotation, Slerp
from common import *

cv2.setNumThreads(1)

def camera(fx, fy, cx, cy, w, h, k1=0., k2=0., p1=0., p2=0., k3=0.):
    return dict(camera_model='brown', parameter_source='imported', allow_refinement=False,
                fx=float(fx), fy=float(fy), cx=float(cx), cy=float(cy), width=int(w), height=int(h),
                k1=float(k1), k2=float(k2), k3=float(k3), k4=0., p1=float(p1), p2=float(p2))

def eth3d(scene):
    src = Path('/home/recon/data/00scene/sfm/eth3d/raw') / scene
    meta = load(src / 'scene_meta.json')
    frames = sorted(meta['frames'], key=lambda f: f['image'])
    items, cams, gt = [], [], {}
    keys = {}
    for f in frames:
        s = min(1., 1600. / max(f['w'], f['h']))
        w, h = round(f['w'] * s), round(f['h'] * s)
        sx, sy = w / f['w'], h / f['h']
        c = camera(f['fl_x'] * sx, f['fl_y'] * sy, f['cx'] * sx, f['cy'] * sy, w, h)
        key = json.dumps(c, sort_keys=True)
        if key not in keys:
            keys[key] = len(cams)
            cams.append(c)
        name = Path(f['image']).name
        items.append(dict(source=str(src / f['image']), name=name, camera_index=keys[key],
                          size=[w, h]))
        T = np.array(f['transform_matrix'], dtype=float)
        gt[name] = dict(C=T[:3, 3].tolist(), R=T[:3, :3].T.tolist())
    return src, items, cams, gt, dict(total_images=len(frames), sampling='all',
                                     distortion='none (undistorted ETH3D images)',
                                     ground_truth='ETH3D reference camera poses')

def interpolate(ts, positions, rotations, query):
    ts = np.asarray(ts, dtype=np.int64)
    out = {}
    for name, t in query:
        j = int(np.searchsorted(ts, t))
        if j < len(ts) and ts[j] == t:
            a = b = j
        else:
            a, b = j - 1, j
        if a < 0 or b >= len(ts) or ts[b] - ts[a] > 20_000_000:
            continue
        if a == b:
            p = positions[a]
            R = rotations[a].as_matrix()
        else:
            u = float(ts[b] - ts[a])
            v = float(t - ts[a]) / u
            p = (1 - v) * positions[a] + v * positions[b]
            R = Slerp([0., 1.], rotations[[a, b]])([v]).as_matrix().reshape(3, 3)
        out[name] = (p, R)
    return out

def euroc(seq, count=120):
    src = Path('/home/recon/vrdata2/000_open_datasets/slam_dataset/EurocDataset/extracted') / seq / 'mav0'
    cal = yaml.safe_load((src / 'cam0/sensor.yaml').read_text())
    files = sorted((src / 'cam0/data').glob('*.png'))
    idx = np.unique(np.linspace(0, len(files) - 1, count).round().astype(int))
    selected = [files[i] for i in idx]
    fx, fy, cx, cy = cal['intrinsics']
    k1, k2, op1, op2 = cal['distortion_coefficients']
    w, h = cal['resolution']
    cams = [camera(fx, fy, cx, cy, w, h, k1, k2, p1=op2, p2=op1)]
    items = [dict(source=str(p), name=p.name, camera_index=0, size=[w, h]) for p in selected]
    rows = list(csv.reader(open(src / 'state_groundtruth_estimate0/data.csv')))[1:]
    ts = [int(r[0]) for r in rows]
    pos = np.array([[float(x) for x in r[1:4]] for r in rows])
    rot = Rotation.from_quat([[float(r[5]), float(r[6]), float(r[7]), float(r[4])] for r in rows])
    T = np.array(cal['T_BS']['data'], dtype=float).reshape(4, 4)
    gt = {}
    for name, (p, R) in interpolate(ts, pos, rot, [(p.name, int(p.stem)) for p in selected]).items():
        gt[name] = dict(C=(p + R @ T[:3, 3]).tolist(), R=(R @ T[:3, :3]).T.tolist())
    return src, items, cams, gt, dict(total_images=len(files), sampling='uniform over full sequence',
        distortion='OpenCV radial-tangential', opencv_distortion=[k1, k2, op1, op2],
        T_BS=T.tolist(), ground_truth='EuRoC state_groundtruth_estimate0, transformed to cam0')

def tum(count=100):
    src = Path('/home/recon/data/00scene/sfm/tum-rgbd/rgbd_dataset_freiburg1_xyz')
    def read(p):
        return [l.split() for l in open(p) if l.strip() and not l.startswith('#')]
    rgb = read(src / 'rgb.txt')
    idx = np.unique(np.linspace(0, len(rgb) - 1, count).round().astype(int))
    selected = [rgb[i] for i in idx]
    # TUM RGB-D freiburg1 calibration, ROS default intrinsics are rectified;
    # use the published original calibration for the raw images.
    d = [0.2624, -0.9531, -0.0054, 0.0026, 1.1633]
    k1, k2, op1, op2, k3 = d
    cams = [camera(517.3, 516.5, 318.6, 255.3, 640, 480, k1, k2, p1=op2, p2=op1, k3=k3)]
    items = [dict(source=str(src / r[1]), name=Path(r[1]).name, camera_index=0, size=[640, 480])
             for r in selected]
    rows = read(src / 'groundtruth.txt')
    ns = lambda x: int(round(float(x) * 1e9))
    ts = [ns(r[0]) for r in rows]
    pos = np.array([[float(x) for x in r[1:4]] for r in rows])
    rot = Rotation.from_quat([[float(x) for x in r[4:8]] for r in rows])
    gt = {}
    for name, (p, R) in interpolate(ts, pos, rot,
            [(Path(r[1]).name, ns(r[0])) for r in selected]).items():
        gt[name] = dict(C=p.tolist(), R=R.T.tolist())
    return src, items, cams, gt, dict(total_images=len(rgb), sampling='uniform over full sequence',
        distortion='OpenCV radial-tangential', opencv_distortion=d,
        ground_truth='TUM RGB-D motion capture')

def prepare(name):
    root = W / name
    images = root / 'images'
    if name.startswith('eth3d-'):
        result = eth3d(name[len('eth3d-'):])
    elif name == 'euroc-v1-01':
        result = euroc('V1_01_easy')
    elif name == 'euroc-v1-03':
        result = euroc('V1_03_difficult')
    elif name == 'tum-fr1-xyz':
        result = tum()
    else:
        raise ValueError(name)
    src, items, cams, gt, info = result
    images.mkdir(parents=True, exist_ok=True)

    def write(it):
        dst = images / it['name']
        if name.startswith('eth3d-'):
            im = cv2.imread(it['source'], cv2.IMREAD_COLOR)
            if im is None:
                raise RuntimeError(it['source'])
            im = cv2.resize(im, tuple(it['size']), interpolation=cv2.INTER_AREA)
            if not cv2.imwrite(str(dst), im, [cv2.IMWRITE_PNG_COMPRESSION, 3]):
                raise RuntimeError(str(dst))
        else:
            shutil.copyfile(it['source'], dst)
        it['sha256'] = hashlib.sha256(dst.read_bytes()).hexdigest()

    with ThreadPoolExecutor(4) as ex:
        list(ex.map(write, items))
    (root / 'evaluation').mkdir(exist_ok=True)
    save(root / 'evaluation/ground_truth.json', gt)
    save(root / 'calibration.json', cams)
    save(root / 'dataset.json', dict(name=name, source=str(src), images=len(items),
                                    ground_truth_images=len(gt), cameras=cams, **info,
                                    files=items))
    print(name, len(items), 'images', len(gt), 'ground truth', len(cams), 'cameras', flush=True)

if __name__ == '__main__':
    for n in sys.argv[1:] or DATASETS:
        prepare(n)
