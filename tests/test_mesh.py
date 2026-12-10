"""The mesh of a made-up cloud: a block on the turntable, with noise and stray points."""
import sys
from pathlib import Path

import numpy as np
import open3d as o3d

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "tools"))
from mesh import make_mesh


def test_mesh_follows_the_block_and_ignores_table_and_strays():
    rng = np.random.default_rng(0)
    size = np.array([16, 10, 20])
    points, normals = [], []
    for axis, side in ((0, -1), (0, 1), (1, -1), (1, 1), (2, 1)):  # four sides and the top; the underside is unseen
        p = rng.uniform(-0.5, 0.5, (12000, 3))
        p[:, axis] = side / 2
        p = p * size + rng.normal(0, 0.03, p.shape)
        points.append(p + [0, 0, 10])
        normals.append(np.tile(np.eye(3)[axis] * side, (len(p), 1)))
    table = np.c_[rng.uniform(-15, 15, (8000, 2)), rng.normal(0, 0.03, 8000)]
    strays = rng.uniform([-15, -15, 1], [15, 15, 25], (40, 3))
    points += [table, strays]
    normals += [np.tile([0.0, 0, 1], (8000, 1)), np.tile([0.0, 0, 1], (40, 1))]
    cloud = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(np.concatenate(points)))
    cloud.normals = o3d.utility.Vector3dVector(np.concatenate(normals))

    v = np.asarray(make_mesh(cloud).vertices)
    beyond = np.abs(v - [0, 0, 10]) - size / 2
    off = np.where((beyond > 0).any(1), np.linalg.norm(beyond.clip(0), axis=1), -beyond.max(1))
    print(f"distance to the true block: median {np.median(off):.3f} mm, 99 % below {np.percentile(off, 99):.3f} mm")
    assert np.median(off) < 0.03 and np.percentile(off, 99) < 0.4
    assert v[:, 2].min() > 0.4  # neither the turntable nor an invented underside
