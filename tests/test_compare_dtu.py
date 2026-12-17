"""The benchmark's rules on made-up clouds whose errors are known exactly."""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "tools"))
from compare_dtu import errors, thin_out


def sheet(z, x1=30.0, step=0.25):
    x, y = np.meshgrid(np.arange(0, x1, step), np.arange(0, 30, step))
    return np.c_[x.ravel(), y.ravel(), np.full(x.size, z)]


def test_thinned_points_keep_their_distance():
    points = thin_out(np.random.default_rng(1).uniform(0, 5, (5000, 3)) * [1, 1, 0.01], 0.2)
    gaps = np.linalg.norm(points[:, None] - points[None], axis=2) + 10 * np.eye(len(points))
    assert gaps.min() > 0.2 and len(points) > 300


def test_errors_count_only_where_the_benchmark_says():
    region = np.ones((31, 31, 21), bool)
    region[:10] = False  # x < 9.5 mm was not scanned
    box, table = np.array([[0.0, 0, 0], [30, 30, 20]]), np.array([0, 0, 1.0, -5])  # the table is at z = 5
    scan = np.concatenate([sheet(10), sheet(4)])  # the object, and a piece of floor below the table
    cloud = np.concatenate([sheet(10.4, 20), [[50, 50, 50]]])  # 0.4 mm too high, only up to x = 20, and one point far outside
    points, to_scan, truth, to_cloud = errors(cloud, scan, region, box, table)
    assert points[:, 0].min() >= 9.5 and points[:, 0].max() < 20
    assert np.allclose(to_scan, 0.4)
    assert (truth[:, 2] == 10).all()
    assert np.allclose(to_cloud[truth[:, 0] < 19], 0.4) and to_cloud[truth[:, 0] > 25].min() > 5
