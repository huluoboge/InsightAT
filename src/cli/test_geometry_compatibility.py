#!/usr/bin/env python3
"""Regression tests for default pinhole geometry, tracks, focal estimation and export."""

import argparse
import copy
import itertools
import json
import math
import random
import shutil
import struct
import subprocess
import sys
import tempfile
import unittest
import zlib
from pathlib import Path

BUILD = Path()


def write_idc(path, meta, blobs):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    meta = copy.deepcopy(meta)
    payload = bytearray()
    descriptors = []
    for name, dtype, shape, data in blobs:
        descriptors.append(
            dict(name=name, dtype=dtype, shape=shape, offset=len(payload), size=len(data))
        )
        payload.extend(data)
    meta["blobs"] = descriptors
    header = json.dumps(meta).encode()
    out = b"ISAT" + struct.pack("<I", 1) + struct.pack("<Q", len(header)) + header
    out += b"\0" * ((-len(out)) % 8)
    path.write_bytes(out + payload)


def read_idc(path):
    data = Path(path).read_bytes()
    size = struct.unpack_from("<Q", data, 8)[0]
    meta = json.loads(data[16 : 16 + size])
    offset = 16 + size
    offset += (-offset) % 8
    blobs = {
        b["name"]: data[offset + b["offset"] : offset + b["offset"] + b["size"]]
        for b in meta.get("blobs", [])
    }
    return meta, blobs


def floats(values):
    values = list(values)
    return struct.pack(f"<{len(values)}f", *values)


def unpack_floats(data):
    return struct.unpack(f"<{len(data) // 4}f", data)


def matrix_blob(name, matrix):
    return (name, "float32", [3, 3], floats(v for row in matrix for v in row))


def write_png(path, width, height):
    def chunk(kind, data):
        return (
            struct.pack(">I", len(data))
            + kind
            + data
            + struct.pack(">I", zlib.crc32(kind + data) & 0xFFFFFFFF)
        )

    raw = b"".join(b"\0" + b"\x80" * width for _ in range(height))
    Path(path).write_bytes(
        b"\x89PNG\r\n\x1a\n"
        + chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, 0, 0, 0, 0))
        + chunk(b"IDAT", zlib.compress(raw))
        + chunk(b"IEND", b"")
    )


def camera(model="brown", **kwargs):
    c = dict(
        camera_model=model,
        width=640,
        height=480,
        fx=500.0,
        fy=500.0,
        cx=320.0,
        cy=240.0,
        k1=0.0,
        k2=0.0,
        k3=0.0,
        k4=0.0,
        p1=0.0,
        p2=0.0,
        parameter_source="user",
        allow_refinement=False,
    )
    c.update(kwargs)
    return c


def project(c, p):
    x, y, z = p
    if c["camera_model"] == "equirectangular":
        return (
            (math.atan2(x, z) / (2 * math.pi) + 0.5) * c["width"],
            (math.atan2(y, math.hypot(x, z)) / math.pi + 0.5) * c["height"],
        )
    if c["camera_model"] == "opencv_fisheye":
        r = math.hypot(x, y)
        theta = math.atan2(r, z)
        td = theta * (
            1
            + c["k1"] * theta**2
            + c["k2"] * theta**4
            + c["k3"] * theta**6
            + c["k4"] * theta**8
        )
        u, v = (td * x / r, td * y / r) if r > 0 else (0.0, 0.0)
    else:
        a, b = x / z, y / z
        r2 = a * a + b * b
        radial = 1 + c["k1"] * r2 + c["k2"] * r2**2 + c["k3"] * r2**3
        u = a * radial + 2 * c["p2"] * a * b + c["p1"] * (r2 + 2 * a * a)
        v = b * radial + 2 * c["p1"] * a * b + c["p2"] * (r2 + 2 * b * b)
    return c["fx"] * u + c["cx"], c["fy"] * v + c["cy"]


def matmul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def transpose(a):
    return [list(row) for row in zip(*a)]


def inverse_k(c):
    return [
        [1 / c["fx"], 0, -c["cx"] / c["fx"]],
        [0, 1 / c["fy"], -c["cy"] / c["fy"]],
        [0, 0, 1],
    ]


def fundamental(c, t):
    # Pure translation: E = [t]x.
    e = [[0, -t[2], t[1]], [t[2], 0, -t[0]], [-t[1], t[0], 0]]
    k = inverse_k(c)
    return matmul(transpose(k), matmul(e, k))


def essential_from_fundamental(f, c):
    """Project K^T F K onto the essential manifold using Jacobi eigenanalysis."""
    k = [[c["fx"], 0, c["cx"]], [0, c["fy"], c["cy"]], [0, 0, 1]]
    a = matmul(transpose(k), matmul(f, k))
    m = matmul(transpose(a), a)
    v = [[float(i == j) for j in range(3)] for i in range(3)]
    for _ in range(50):
        for p, q in ((0, 1), (0, 2), (1, 2)):
            if abs(m[p][q]) < 1e-30:
                continue
            theta = (m[q][q] - m[p][p]) / (2 * m[p][q])
            t = (1 if theta >= 0 else -1) / (abs(theta) + math.sqrt(theta * theta + 1))
            co = 1 / math.sqrt(t * t + 1)
            si = t * co
            j = [[float(i == l) for l in range(3)] for i in range(3)]
            j[p][p] = co
            j[q][q] = co
            j[p][q] = si
            j[q][p] = -si
            m = matmul(transpose(j), matmul(m, j))
            v = matmul(v, j)
    order = sorted(range(3), key=lambda i: m[i][i], reverse=True)
    singular = [math.sqrt(max(0.0, m[i][i])) for i in order]
    avg = (singular[0] + singular[1]) / 2
    result = [[0.0] * 3 for _ in range(3)]
    for rank in range(2):
        i = order[rank]
        vi = [v[r][i] for r in range(3)]
        ui = [sum(a[r][l] * vi[l] for l in range(3)) / singular[rank] for r in range(3)]
        for r in range(3):
            for l in range(3):
                result[r][l] += avg * ui[r] * vi[l]
    return result


def matrix_distance(a, b):
    a = [x for row in a for x in row]
    b = [x for row in b for x in row]
    na = math.sqrt(sum(x * x for x in a))
    nb = math.sqrt(sum(x * x for x in b))
    a = [x / na for x in a]
    b = [x / nb for x in b]
    return min(
        math.sqrt(sum((x - y) ** 2 for x, y in zip(a, b))),
        math.sqrt(sum((x + y) ** 2 for x, y in zip(a, b))),
    )


class GeometryCompatibility(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory(prefix="isat-geometry-")
        self.root = Path(self.tmp.name)

    def tearDown(self):
        self.tmp.cleanup()

    def run_tool(self, tool, *args, ok=True):
        p = subprocess.run(
            [str(BUILD / tool), *map(str, args)],
            text=True,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            timeout=90,
        )
        if ok:
            self.assertEqual(p.returncode, 0, f"{tool} {args}\n{p.stdout}\n{p.stderr}")
        return p

    def save(self, name, value):
        p = self.root / name
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(json.dumps(value))
        return p

    def scene(self, cameras, centers, count=120, noise=0.0):
        rng = random.Random(7)
        points = [
            (rng.uniform(-2.0, 2.0), rng.uniform(-1.4, 1.4), rng.uniform(4.0, 9.0))
            for _ in range(count)
        ]
        images = []
        for i in range(len(centers)):
            images.append(
                dict(image_index=i, camera_index=min(i, len(cameras) - 1), path=f"{i}.png")
            )
        proj = self.save("images.json", dict(images=images, cameras=cameras))
        pairs = list(itertools.combinations(range(len(centers)), 2))
        pair_file = self.save(
            "pairs.json", dict(pairs=[dict(image1_index=i, image2_index=j) for i, j in pairs])
        )
        matches = {}
        for i, j in pairs:
            coords = []
            for p in points:
                for v in (i, j):
                    c = cameras[images[v]["camera_index"]]
                    u, w = project(c, [p[k] - centers[v][k] for k in range(3)])
                    coords.extend([u + rng.gauss(0, noise), w + rng.gauss(0, noise)])
            matches[(i, j)] = coords
            self.write_match(i, j, coords)
        return proj, pair_file, matches, points

    def write_match(self, i, j, coords):
        n = len(coords) // 4
        write_idc(
            self.root / "match" / f"{i}_{j}.isat_match",
            dict(schema_version="1.0", task_type="feature_matching"),
            [
                (
                    "indices",
                    "uint16",
                    [n, 2],
                    struct.pack(f"<{2*n}H", *[v for k in range(n) for v in (k, k)]),
                ),
                ("coords_pixel", "float32", [n, 4], floats(coords)),
            ],
        )

    def geo(self, proj, pairs, name, *extra):
        out = self.root / name
        p = self.run_tool(
            "isat_geo",
            "-i",
            pairs,
            "-m",
            self.root / "match",
            "-o",
            out,
            "-l",
            proj,
            "--backend",
            "cpu",
            "--output-format",
            "geo",
            "-n",
            200,
            *extra,
        )
        return out, p

    def test_b4_track_mask_priority(self):
        c = camera()
        proj, pairs, _, _ = self.scene([c], [(0, 0, 0), (0.5, 0, 0)], count=30)
        geo = self.root / "geo"
        f = [1] * 30
        e = [1] * 12 + [0] * 18

        def build(name, *extra, fmask=f):
            blobs = [("E_inliers", "uint8", [30], bytes(e))]
            if fmask is not None:
                blobs.append(("F_inliers", "uint8", [30], bytes(fmask)))
            write_idc(geo / "0_1.isat_geo", dict(geometry={}), blobs)
            out = self.root / f"{name}.isat_tracks"
            self.run_tool(
                "isat_tracks",
                "-i",
                pairs,
                "-m",
                self.root / "match",
                "-g",
                geo,
                "-l",
                proj,
                "-o",
                out,
                *extra,
            )
            meta, _ = read_idc(out)
            return meta["num_observations"]

        self.assertEqual(build("default"), 60)
        self.assertEqual(build("fallback", fmask=None), 24)
        self.assertEqual(build("calibrated", "--calibrated-tracks"), 24)

        fish = camera("opencv_fisheye")
        data = json.loads(proj.read_text())
        data["cameras"] = [fish]
        proj.write_text(json.dumps(data))
        self.assertEqual(build("fisheye"), 24)

    def test_b11_b18_distorted_brown_geometry_and_focal(self):
        c = camera(k1=-0.12, k2=0.03)
        centers = [(0, 0, 0), (0.6, 0.1, 0), (1.2, -0.1, 0.1), (-0.5, 0.3, 0)]
        proj, pairs, _, _ = self.scene([c], centers, count=120)
        default, _ = self.geo(proj, pairs, "default")
        for i, j in itertools.combinations(range(4), 2):
            meta, blobs = read_idc(default / f"{i}_{j}.isat_geo")
            self.assertFalse(meta["geometry"]["F"]["calibrated"])
            self.assertEqual(meta["geometry"]["F"]["residual_domain"], "pixel")
            self.assertIn("F_matrix", blobs)

        optional, _ = self.geo(proj, pairs, "optional", "--undistorted-fundamental")
        meta, blobs = read_idc(optional / "0_1.isat_geo")
        self.assertTrue(meta["geometry"]["F"]["calibrated"])
        self.assertIn("F_pixel_matrix", blobs)

        def focal(directory, name):
            out = self.root / f"{name}.json"
            p = self.run_tool(
                "isat_focal_from_geo",
                "-p",
                proj,
                "-g",
                directory,
                "-o",
                out,
                "--min-pairs",
                1,
                "--no-ceres",
                1,
                ok=False,
            )
            return p, out

        p, out = focal(default, "focal-default")
        self.assertEqual(p.returncode, 0, p.stdout + p.stderr)
        self.assertAlmostEqual(json.loads(out.read_text())["cameras"][0]["fx"], 500, delta=60)

        # Exact synthetic pixel matrices make the comparison independent of noise.
        pixel = self.root / "pixel"
        normalized = self.root / "normalized"
        separate = self.root / "separate"
        for i, j in itertools.combinations(range(4), 2):
            t = [centers[j][k] - centers[i][k] for k in range(3)]
            fp = fundamental(c, [-v for v in t])
            en = [[0, t[2], -t[1]], [-t[2], 0, t[0]], [t[1], -t[0], 0]]
            write_idc(
                pixel / f"{i}_{j}.isat_geo",
                dict(geometry=dict(F=dict(calibrated=False))),
                [matrix_blob("F_matrix", fp)],
            )
            write_idc(normalized / f"{i}_{j}.isat_geo",
                      dict(geometry=dict(F=dict(calibrated=True))),
                      [matrix_blob("F_matrix", en)])
            write_idc(
                separate / f"{i}_{j}.isat_geo",
                dict(geometry=dict(F=dict(calibrated=True))),
                [matrix_blob("F_matrix", en), matrix_blob("F_pixel_matrix", fp)],
            )

        p1, o1 = focal(pixel, "focal-pixel")
        self.assertEqual(p1.returncode, 0, p1.stdout + p1.stderr)
        p2, o2 = focal(normalized, "focal-normalized")
        self.assertNotEqual(p2.returncode, 0)
        self.assertFalse(o2.exists())
        self.assertIn("Skipping calibrated normalized fundamental matrix", p2.stderr)
        p3, o3 = focal(separate, "focal-separate")
        self.assertEqual(p3.returncode, 0, p3.stdout + p3.stderr)
        self.assertAlmostEqual(
            json.loads(o1.read_text())["cameras"][0]["fx"],
            json.loads(o3.read_text())["cameras"][0]["fx"],
            places=6,
        )

        packed, _ = self.geo(
            proj, pairs, "packed", "--undistorted-fundamental", "--output-format", "geopack"
        )
        pack = next(packed.glob("*.isat_geopack"))
        meta, blobs = read_idc(pack)
        self.assertIn("pair/0_1/F_pixel_matrix", blobs)
        p4, o4 = focal(packed, "focal-packed")
        self.assertEqual(p4.returncode, 0, p4.stdout + p4.stderr)
        self.assertAlmostEqual(json.loads(o4.read_text())["cameras"][0]["fx"], 500, delta=60)

    def test_b18_optional_undistorted_geometry_falls_back(self):
        c = camera(k1=-0.5)
        proj, pairs, matches, _ = self.scene([c], [(0, 0, 0), (0.6, 0.1, 0)])
        coords = list(matches[(0, 1)])
        # r - 0.5*r^3 cannot reach 0.8 on its central monotonic branch.
        coords[0] = c["cx"] + 0.8 * c["fx"]
        coords[1] = c["cy"]
        self.write_match(0, 1, coords)
        out, _ = self.geo(proj, pairs, "fallback", "--undistorted-fundamental")
        meta, blobs = read_idc(out / "0_1.isat_geo")
        self.assertFalse(meta["geometry"]["F"]["calibrated"])
        self.assertEqual(meta["geometry"]["F"]["residual_domain"], "pixel")
        self.assertIn("F_matrix", blobs)
        default, _ = self.geo(proj, pairs, "default")
        _, default_blobs = read_idc(default / "0_1.isat_geo")
        self.assertEqual(blobs["F_matrix"], default_blobs["F_matrix"])

    def test_b19_default_essential_mask_and_two_view(self):
        c = camera(fy=200.0)
        proj, pairs, matches, _ = self.scene([c], [(0, 0, 0), (0.6, 0.3, 0.4)], count=160, noise=1.5)
        out, _ = self.geo(proj, pairs, "default", "--twoview", "--min-points", 20)
        meta, blobs = read_idc(out / "0_1.isat_geo")
        e = unpack_floats(blobs["E_matrix"])
        coords = unpack_floats(floats(matches[(0, 1)]))
        threshold = 2.0 / math.sqrt(math.sqrt(c["fx"] * c["fy"] * c["fx"] * c["fy"]))
        expected = []
        for k in range(len(coords) // 4):
            u1, v1, u2, v2 = coords[4 * k : 4 * k + 4]
            x1, y1 = (u1 - c["cx"]) / c["fx"], (v1 - c["cy"]) / c["fy"]
            x2, y2 = (u2 - c["cx"]) / c["fx"], (v2 - c["cy"]) / c["fy"]
            a = e[0] * x1 + e[1] * y1 + e[2]
            b = e[3] * x1 + e[4] * y1 + e[5]
            d = e[6] * x1 + e[7] * y1 + e[8]
            r = a * x2 + b * y2 + d
            p = e[0] * x2 + e[3] * y2 + e[6]
            q = e[1] * x2 + e[4] * y2 + e[7]
            den = a * a + b * b + p * p + q * q
            expected.append(1 if r * r / den < threshold * threshold else 0)
        actual = list(blobs["E_inliers"])
        differences = sum(a != b for a, b in zip(actual, expected))
        self.assertEqual(differences, 0)
        self.assertTrue(meta["twoview"]["stable"])

        # The default two-view reconstruction derives its essential matrix from F.
        def as_matrix(name):
            values = unpack_floats(blobs[name])
            return [list(values[i : i + 3]) for i in range(0, 9, 3)]

        r = as_matrix("R_matrix")
        t = unpack_floats(blobs["t_vector"])
        skew = [[0, -t[2], t[1]], [t[2], 0, -t[0]], [-t[1], t[0], 0]]
        recovered = matmul(skew, r)
        derived = essential_from_fundamental(as_matrix("F_matrix"), c)
        estimated = as_matrix("E_matrix")
        self.assertGreater(matrix_distance(derived, estimated), 0.005)
        self.assertLess(matrix_distance(recovered, derived), 0.001)

    def test_b12_binary_undistorted_reprojection_error(self):
        for model in ("brown", "opencv_fisheye", "equirectangular"):
            with self.subTest(model=model):
                if model == "equirectangular":
                    c = camera(model, width=640, height=320)
                elif model == "brown":
                    c = camera(model, k1=-0.28, k2=0.07, p1=0.001)
                else:
                    c = camera(model, k1=-0.02, k2=0.005)
                d = self.root / model
                d.mkdir()
                images = []
                for i in range(2):
                    path = d / f"{i}.png"
                    write_png(path, c["width"], c["height"])
                    images.append(dict(image_index=i, camera_index=0, path=str(path)))
                centers = [(0.0, 0.0, 0.0), (0.3, 0.0, 0.0)]
                points = [(1.8, 1.0, 4.0), (-1.6, -1.1, 5.0), (1.2, -0.8, 3.5)]
                xyz, offsets, obs_i, obs_f, us, vs = [], [0], [], [], [], []
                for p in points:
                    xyz.extend(p)
                    for i in range(2):
                        u, v = project(c, [p[k] - centers[i][k] for k in range(3)])
                        if model == "equirectangular":
                            u -= 0.5
                            v -= 0.5
                        obs_i.append(i)
                        obs_f.append(len(obs_f))
                        us.append(u)
                        vs.append(v)
                    offsets.append(len(obs_i))
                n, m = len(points), len(obs_i)
                tracks = d / "tracks.isat_tracks"
                write_idc(
                    tracks,
                    dict(
                        num_images=2,
                        num_observations=m,
                        num_tracks=n,
                        schema_version="1.1",
                        task_type="tracks",
                        image_indices=[0, 1],
                    ),
                    [
                        ("track_xyz", "float32", [n, 3], floats(xyz)),
                        ("track_flags", "uint8", [n], bytes([5]) * n),
                        ("track_obs_offset", "uint32", [n + 1], struct.pack(f"<{n+1}I", *offsets)),
                        ("obs_image_index", "uint32", [m], struct.pack(f"<{m}I", *obs_i)),
                        ("obs_feature_id", "uint32", [m], struct.pack(f"<{m}I", *obs_f)),
                        ("obs_u", "float32", [m], floats(us)),
                        ("obs_v", "float32", [m], floats(vs)),
                        ("obs_scale", "float32", [m], floats([1.0] * m)),
                        ("obs_flags", "uint8", [m], bytes([1]) * m),
                    ],
                )
                proj = d / "project.json"
                proj.write_text(json.dumps(dict(images=images, cameras=[c])))
                poses = d / "poses.json"
                poses.write_text(
                    json.dumps(
                        dict(
                            cameras=[c],
                            poses=[
                                dict(image_index=i, R=[1, 0, 0, 0, 1, 0, 0, 0, 1], C=list(centers[i]))
                                for i in range(2)
                            ],
                        )
                    )
                )
                out = d / "out"
                extra = ["--full-frame-pinhole"] if model == "opencv_fisheye" else []
                self.run_tool(
                    "isat_undistort", "-p", proj, "-j", poses, "-t", tracks, "-o", out,
                    "--binary", *extra,
                )
                data = (out / "colmap/sparse/0/points3D.bin").read_bytes()
                count = struct.unpack_from("<Q", data, 0)[0]
                self.assertEqual(count, n)
                offset = 8
                for _ in range(count):
                    values = struct.unpack_from("<Q3d3BdQ", data, offset)
                    error, length = values[7], values[8]
                    self.assertTrue(math.isfinite(error))
                    self.assertLess(error, 0.01)
                    offset += struct.calcsize("<Q3d3BdQ") + 8 * length

    def test_b20_retrieval_routes_camera_models(self):
        tools = self.root / "tools"
        tools.mkdir()
        shutil.copy2(BUILD / "isat_retrieval_match", tools / "isat_retrieval_match")
        log = self.root / "calls.jsonl"
        mock = f"""#!{sys.executable}
import json, sys
from pathlib import Path
name = Path(sys.argv[0]).name
args = sys.argv[1:]
with open({str(log)!r}, "a") as f:
    f.write(json.dumps(dict(tool=name, args=args)) + "\\n")
if "--output-pairs-json" in args:
    p = Path(args[args.index("--output-pairs-json") + 1])
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(json.dumps(dict(pairs=[dict(image1_index=0, image2_index=1)])))
if name in ("isat_geo", "isat_geo_cuda"):
    p = Path(args[args.index("-o") + 1])
    p.mkdir(parents=True, exist_ok=True)
    (p / "pairs.json").write_text(json.dumps(dict(pairs=[dict(image1_index=0, image2_index=1)])))
"""
        for name in ("isat_cpu_cascade_hashing_match", "isat_geo", "isat_geo_cuda"):
            p = tools / name
            p.write_text(mock)
            p.chmod(0o755)
        features = self.root / "features"
        features.mkdir()
        cases = [
            (["brown", "brown"], [], "isat_geo_cuda", None),
            (["opencv_fisheye", "opencv_fisheye"], [], "isat_geo", "poselib"),
            (["brown", "opencv_fisheye"], [], "isat_geo", "gpu"),
            (["equirectangular", "equirectangular"], [], "isat_geo", "poselib"),
            (["spherical", "spherical"], [], "isat_geo", "poselib"),
            (["opencv_fisheye", "opencv_fisheye"], ["--bearing-cuda"], "isat_geo_cuda", None),
            (["brown", "brown"], ["--calibrated-mixed"], "isat_geo", "cpu"),
        ]
        for index, (models, extra, expected, backend) in enumerate(cases):
            with self.subTest(models=models, extra=extra):
                log.write_text("")
                proj = self.save(
                    "retrieval.json",
                    dict(
                        images=[dict(image_index=i, camera_index=i, path=f"{i}.png") for i in range(2)],
                        cameras=[camera(m) for m in models],
                    ),
                )
                p = subprocess.run(
                    [
                        str(tools / "isat_retrieval_match"),
                        "-l", str(proj),
                        "-f", str(features),
                        "-w", str(self.root / f"retrieval-{index}"),
                        "-o", str(self.root / f"retrieval-{index}.json"),
                        "--match-impl", "cascade",
                        *extra,
                    ],
                    text=True,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.PIPE,
                    timeout=30,
                )
                self.assertEqual(p.returncode, 0, p.stdout + p.stderr)
                calls = [json.loads(line) for line in log.read_text().splitlines()]
                geo = [c for c in calls if c["tool"] in ("isat_geo", "isat_geo_cuda")]
                self.assertEqual(len(geo), 1)
                self.assertEqual(geo[0]["tool"], expected)
                if backend:
                    args = geo[0]["args"]
                    self.assertEqual(args[args.index("--backend") + 1], backend)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--build", required=True, type=Path)
    args, rest = parser.parse_known_args()
    BUILD = args.build.resolve()
    unittest.main(argv=[sys.argv[0]] + rest)
