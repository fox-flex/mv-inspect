"""The two DTU objects with OpenMVS, from the same photos and cameras as build/dense_dtu.

    python tools/openmvs_dtu.py ../openmvs

Needs data/out/dtu/own_1.ply and own_6.ply: a few of their points tell OpenMVS which photos overlap. Output:
data/out/dtu/openmvs_1.ply and openmvs_6.ply. See tools/openmvs.py for the programs.
"""
import shutil
import sys
from pathlib import Path

import numpy as np
import open3d as o3d
from scipy.linalg import rq

from openmvs import empty_folder, run, write_colmap
from table_map import DATA


def camera(i):
    """Lens matrix (pixels counted from their corner), rotation and translation of a projection matrix."""
    P = np.loadtxt(DATA / f"dtu/Calibration/cal18/pos_{i:03d}.txt")
    K, R = rq(P[:, :3])
    sign = np.diag(np.sign(np.diag(K)))
    K, R = K @ sign, sign @ R
    t = np.linalg.solve(K, P[:, 3])
    if np.linalg.det(R) < 0:
        R, t = -R, -t
    K = K / K[2, 2]
    K[:2, 2] += 0.5
    return K, R, t


if __name__ == "__main__":
    programs = Path(sys.argv[1]).resolve()
    for obj in (1, 6):
        work = DATA / f"out/dtu/openmvs_{obj}"
        empty_folder(work)
        cloud = o3d.io.read_point_cloud(str(DATA / f"out/dtu/own_{obj}.ply"))
        some = np.random.default_rng(0).choice(len(cloud.points), 8000, replace=False)
        points, normals = np.asarray(cloud.points)[some], np.asarray(cloud.normals)[some]
        cameras, seen = [], []
        for i in range(1, 50):
            photo = DATA / f"dtu/Rectified/scan{obj}/rect_{i:03d}_3_r5000.png"
            shutil.copy(photo, work / "images")
            K, R, t = camera(i)
            cameras.append((photo.name, 1600, 1200, K, R, t))
            sight = points + R.T @ t  # from the camera to the points
            facing = -(sight * normals).sum(1) / np.linalg.norm(sight, axis=1)
            seen.append(np.nonzero(facing > 0.4)[0])
        write_colmap(work / "sparse", cameras, points, seen)
        run(work, programs / "InterfaceCOLMAP", "-i", ".", "-o", "scene.mvs", "--image-folder", "images/")
        run(work, programs / "DensifyPointCloud", "scene.mvs", "--resolution-level", "0", "--estimate-roi", "0", "--crop-to-roi", "0")
        shutil.move(work / "scene_dense.ply", work.parent / f"openmvs_{obj}.ply")
        shutil.rmtree(work)  # several GB of depth maps
