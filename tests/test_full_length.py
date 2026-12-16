"""Joining two pictures of the same surface by its texture."""
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "tools"))
from full_length import shift


def test_shift_is_found_to_a_fraction_of_a_pixel():
    rng = np.random.default_rng(0)
    texture = cv2.GaussianBlur(rng.normal(size=(1200, 300)).astype(np.float32), (0, 0), 2)
    for rows in (-12.3, 0.0, 7.6):
        moved = cv2.warpAffine(texture, np.float32([[1, 0, 0], [0, 1, rows]]), (300, 1200), flags=cv2.INTER_CUBIC)
        noisy = [t + rng.normal(0, 0.05, t.shape) for t in (moved, texture)]
        found, match = shift(*noisy)
        assert abs(found - rows) < 0.05 and match > 0.7


def test_other_texture_does_not_match():
    rng = np.random.default_rng(1)
    a, b = (cv2.GaussianBlur(rng.normal(size=(1200, 300)).astype(np.float32), (0, 0), 2) for _ in range(2))
    assert shift(a, b)[1] < 0.2
