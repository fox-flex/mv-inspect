"""Chaining matches between photos into points."""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "tools"))
from part_points import chain


def test_matches_are_chained_and_contradictions_dropped():
    photos = [(0, s) for s in range(5)]
    uv = {p: np.zeros((3, 2)) for p in photos}
    # Feature 0 is the same point in all photos. Feature 1 of photo 0 is matched to two features of photo 1.
    pairs = [(a, b, np.array([[0, 0]])) for a, b in zip(photos, photos[1:])]
    pairs += [(photos[0], photos[1], np.array([[1, 1], [1, 2]]))] + [(a, b, np.array([[1, 1]])) for a, b in zip(photos, photos[1:])]
    assert chain(uv, pairs) == [[(p, 0) for p in photos]]
