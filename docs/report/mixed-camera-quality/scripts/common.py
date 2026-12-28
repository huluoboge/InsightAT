#!/usr/bin/env python3
import copy, hashlib, json, os, struct, sys
from pathlib import Path
import numpy as np

sys.dont_write_bytecode = True
B = Path('/home/recon/Git/04jones/insightat-branches/feature-fisheye')
R = B / 'InsightAT-calibrated-sfm-integration'
P = B / 'pipeline-strategy-20261227'
F = B / 'review-fixes-20261228'
E = Path(__file__).resolve().parent
sys.path.insert(0, str(E))
import evaluate as ev

load, save = ev.load, ev.save


def sha(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def read_idc(path):
    data = Path(path).read_bytes()
    size = struct.unpack_from('<Q', data, 8)[0]
    meta = json.loads(data[16:16 + size])
    off = 16 + size
    off += (-off) % 8
    arr = {}
    for b in meta.get('blobs', []):
        raw = data[off + b['offset']:off + b['offset'] + b['size']]
        arr[b['name']] = raw if b['dtype'] == 'char' else np.frombuffer(
            raw, dtype=b['dtype']).reshape(b['shape'])
    return meta, arr


def env():
    e = dict(os.environ)
    e['LD_LIBRARY_PATH'] = f'{R}/build:/usr/lib/x86_64-linux-gnu/libcudss/12:/usr/local/cuda-12.8/lib64'
    for k in ['OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS', 'NUMEXPR_NUM_THREADS']:
        e[k] = '4'
    e['PYTHONDONTWRITEBYTECODE'] = '1'
    tmp = E / 'tmp'
    tmp.mkdir(exist_ok=True)
    e['TMPDIR'] = str(tmp)
    return e


def internal(c):
    out = {k: c[k] for k in ['camera_model', 'width', 'height', 'fx', 'fy', 'cx', 'cy']}
    out.update(c['distortion'])
    if c['camera_model'] == 'brown':
        out['p1'], out['p2'] = c['distortion'].get('p2', 0), c['distortion'].get('p1', 0)
    if 'theta_max' in c:
        out['theta_max'] = c['theta_max']
    return out


def project(X, c):
    X = np.asarray(X, float).reshape(-1, 3)
    if c['camera_model'] == 'opencv_fisheye':
        return ev.fisheye_project(X, c)
    return ev.project(X, c)


def tracks(path):
    meta, a = read_idc(path)
    off = a['track_obs_offset']
    out = []
    for t in range(len(off) - 1):
        s, e = int(off[t]), int(off[t + 1])
        out.append([(int(a['obs_image_index'][k]), int(a['obs_feature_id'][k])) for k in range(s, e)])
    return meta, a, out


class Work:
    def __init__(self, path):
        self.path = Path(path)
        self.images = load(self.path / 'images_all.json')['images']
        self.names = {im['image_index']: Path(im['path']).name for im in self.images}
        self.ids = {n: i for i, n in self.names.items()}
        self.time_names = sorted(self.ids)
        self.time = {i: self.time_names.index(n) for i, n in self.names.items()}
        cfg = load(self.path / 'pipeline_config.json')
        cams = (cfg.get('effective_camera_document') or cfg['camera_document'])['cameras']
        self.cams = {}
        self.kind = {}
        for im in self.images:
            i = im['image_index']
            parent = Path(im['path']).parent.name
            c = next((c for c in cams if c.get('images') == parent), None)
            if c is None:
                assert len(cams) == 1, (im, cams)
                c = cams[0]
            self.cams[i] = internal(c)
            self.kind[i] = 'F' if c['camera_model'] == 'opencv_fisheye' else 'P'
        self._geo = None
        self._feat = {}

    def label(self, i):
        return f'{self.time[i]}{self.kind[i]}'

    def pair_kind(self, i, j):
        return ''.join(sorted([self.kind[i], self.kind[j]]))

    def feature(self, i):
        if i not in self._feat:
            self._feat[i] = read_idc(self.path / 'feat' / f'{i}.isat_feat')[1]
        return self._feat[i]

    def matches(self):
        out = {}
        for p in sorted((self.path / 'match').glob('*.isat_match')):
            m, a = read_idc(p)
            key = (m['image_pair']['image1_index'], m['image_pair']['image2_index'])
            out[key] = a
        return out

    def geometry(self):
        if self._geo is None:
            out = {}
            for p in sorted((self.path / 'geo').glob('*.isat_geopack')):
                _, a = read_idc(p)
                for k, v in a.items():
                    _, pair, field = k.split('/')
                    i, j = map(int, pair.split('_'))
                    out.setdefault((i, j), {})[field] = json.loads(v) if field == 'meta_json' else v
            self._geo = out
        return self._geo

    def poses(self, checkpoint=False):
        if checkpoint:
            c = load(self.path / 'incremental_sfm/final_refinement/checkpoint/checkpoint.json')
            return {
                self.names[i]: dict(C=np.array(q['C'], float), R=np.array(q['R'], float).reshape(3, 3))
                for i, q in enumerate(c['poses']) if q.get('registered', True)
            }
        p = self.path / 'incremental_sfm/poses.json'
        if not p.exists():
            return {}
        return ev.poses_from(load(p), self.names)
