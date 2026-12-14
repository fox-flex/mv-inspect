"""Signed distance to a CAD surface: positive outside, negative inside."""
import sys
from pathlib import Path

import numpy as np
import open3d as o3d

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "tools"))
from deviation import colour, distance


def test_distance_has_the_right_size_and_sign():
    box = o3d.geometry.TriangleMesh.create_box(10, 20, 30)  # one corner at the origin
    off = distance(box)(np.array([[5, 10, 30.1], [5, 10, 29.9], [-0.25, 10, 15], [0.25, 10, 15], [10.3, 20.4, 15]]))
    assert np.allclose(off, [0.1, -0.1, 0.25, -0.25, 0.5], atol=1e-4)
    too_high, exact, too_low = colour(np.array([0.2, 0, -0.2]))
    assert too_high[0] > 0.7 > too_high[2] and exact.min() > 0.9 and too_low[2] > 0.7 > too_low[0]
