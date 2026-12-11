"""The photos and cameras handed to OpenMVS must fit together, to a fraction of a pixel."""
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "tools"))
import openmvs
from part_points import Camera


def test_exported_camera_points_at_the_dot_in_the_exported_photo(tmp_path, monkeypatch):
    # A camera 35 degrees above the turntable, 900 mm away, with lens distortion and a slightly shifted photo.
    h = np.radians(35)
    eye = 900 * np.array([np.cos(h), 0, np.sin(h)])
    z = -eye / 900
    x = np.cross(z, [0, 0, 1]) / np.linalg.norm(np.cross(z, [0, 0, 1]))
    R = np.stack([x, np.cross(z, x), z])
    pose = [*cv2.Rodrigues(R)[0][:, 0], *(-R @ eye)]
    rig = {"lens": [[13900, 2980, 2040, 0.3, 0.8]], "camera": [pose], "step": [[0, 0, 0.7, 1, -2, 0.1]], "shake": [[[0.3, -0.2]]]}
    dot = np.array([31.0, -22.0, 12.0])

    u, v = Camera(rig, 0, 0).project(dot[None])[0]
    yy, xx = np.mgrid[:4000, :6000]
    photo = (240 * np.exp(-((xx - u) ** 2 + (yy - v) ** 2) / 50)).astype(np.uint8)
    monkeypatch.setattr(openmvs, "load_photo", lambda scan, which: photo)
    w, h, K = openmvs.cut_out("", rig, 24, tmp_path, (0, 0))
    img = cv2.imread(str(tmp_path / openmvs.name((0, 0))), cv2.IMREAD_GRAYSCALE).astype(float)
    assert img.shape == (h, w)

    # Where the dot is, counting pixels from their corner as COLMAP does, and where the exported camera sees it.
    found = np.array([(img * (np.arange(w) + 0.5)).sum(), (img.T * (np.arange(h) + 0.5)).sum()]) / img.sum()
    q = openmvs.quaternion(Camera(rig, 0, 0).R)
    back = cv2.Rodrigues(2 * np.arccos(q[0]) * q[1:] / np.linalg.norm(q[1:]))[0]
    p = K @ (back @ dot + Camera(rig, 0, 0).t)
    assert np.linalg.norm(found - p[:2] / p[2]) < 0.05
