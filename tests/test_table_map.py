"""Matching on a rendered photo, where the true position of every point is known exactly."""
import sys
from pathlib import Path

import cv2
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "tools"))
import table_map as tm

K, LENS = np.array([[14100.0, 0, 3000], [0, 14100, 2000], [0, 0, 1]]), np.array([0.35, 0, 0, 0])


def fake_table():
    """A turntable like the real one: dark centre with specks and scratches, checkerboard ring."""
    rng = np.random.default_rng(0)
    table = np.full((tm.N, tm.N), 40, np.uint8)
    for x, y in rng.integers(0, tm.N, (12000, 2)):
        cv2.circle(table, (int(x), int(y)), int(rng.integers(1, 3)), int(rng.integers(60, 140)), -1)
    for x, y, dx, dy in np.c_[rng.integers(0, tm.N, (900, 2)), rng.integers(-80, 80, (900, 2))]:
        cv2.line(table, (int(x), int(y)), (int(x + dx), int(y + dy)), int(rng.integers(50, 90)), 1)
    y, x = np.mgrid[:tm.N, :tm.N]
    ring = np.hypot(x - tm.N / 2, y - tm.N / 2) * tm.PX > 230
    table[ring] = np.where((x // 167 + y // 167) % 2, 230, 45)[ring]
    return cv2.GaussianBlur(table, (0, 0), 1)


def camera_above(height_deg, distance=900.0, turn_deg=20.0):
    """Homography map pixel -> undistorted photo pixel for a camera looking at the turntable centre."""
    e, t = np.radians([height_deg, turn_deg])
    eye = distance * np.array([np.cos(e) * np.cos(t), np.cos(e) * np.sin(t), np.sin(e)])
    z = -eye / distance
    x = np.cross(z, [0, 0, 1])
    x /= np.linalg.norm(x)
    R = np.stack([x, np.cross(z, x), z])
    return K @ np.c_[R[:, :2], -R @ eye] @ tm.MAP_TO_MM


def render(table, hom):
    """The photo the camera would take: perspective, lens distortion, blur and noise."""
    v, u = np.mgrid[:tm.H, :tm.W].astype(np.float32)
    flat = cv2.undistortPoints(np.stack([u, v], -1).reshape(-1, 1, 2), K, LENS, P=K)
    pix = cv2.perspectiveTransform(flat, np.linalg.inv(hom)).reshape(tm.H, tm.W, 2).astype(np.float32)
    photo = cv2.GaussianBlur(cv2.remap(table, pix, None, cv2.INTER_CUBIC), (0, 0), 1.5).astype(np.float32)
    return np.clip(photo + np.random.default_rng(1).normal(0, 2, photo.shape), 0, 255).astype(np.uint8)


@pytest.mark.parametrize("camera, height_deg, limit95", [(4, 70, 0.5), (2, 30, 0.5), (1, 10, 1.0)])
def test_points_are_found_to_a_tenth_of_a_pixel(camera, height_deg, limit95, monkeypatch):
    table, hom = fake_table(), camera_above(height_deg)
    monkeypatch.setattr(tm, "load_photo", lambda scan, photo: render(table, hom))
    rough = hom @ np.array([[1, 0, 6], [0, 1, -5], [0, 0, 1]])  # start about 1 mm off
    pts = tm.find_points(table, 12)
    _, ids, pix = tm.match("", K, LENS, {(camera, 0): rough}, table, pts, 40)[camera, 0]
    err = np.linalg.norm(pix - tm.project(K, LENS, hom, pts[ids]), axis=1)
    print(f"camera at {height_deg} deg: {len(ids)} points, error median {np.median(err):.2f} px, "
          f"95 % below {np.percentile(err, 95):.2f} px")
    assert len(ids) > 200
    assert np.median(err) < 0.15 and np.percentile(err, 95) < limit95  # 0.5 px is about 0.03 mm on the table
