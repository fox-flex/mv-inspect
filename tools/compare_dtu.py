"""Compare point clouds with the precise 3D scans of the DTU benchmark, by the rules of the benchmark.

    python tools/compare_dtu.py

For both objects from tools/download_dtu.py: every cloud data/out/dtu/<name>_<object>.ply, and the published results of two
other methods. The rules are those of the benchmark's own Matlab code (Jensen et al., CVPR 2014):

    accuracy      distance from the points of a cloud to the scan, for points inside the scanned region
    completeness  distance from the points of the scan to the cloud, for points above the table

Both clouds have at least 0.2 mm between two points, and distances over 20 mm are left out. No alignment is done. Output: a table,
and docs/dtu.png, our clouds with their errors: grey is on the scan, orange is 1 mm or more beside it.
"""
import cv2
import numpy as np
import open3d as o3d
from scipy.io import loadmat
from scipy.spatial import cKDTree

from table_map import DATA

DTU, OUT = DATA / "dtu", DATA / "out/dtu"
SPACING, FAR = 0.2, 20  # mm


def thin_out(points, spacing=SPACING):
    """Takes points in random order and leaves out every one that is too close to a point already taken."""
    points = np.random.default_rng(0).permutation(points)
    tree, keep = cKDTree(points), np.ones(len(points), bool)
    for start in range(0, len(points), 200000):
        for i, near in enumerate(tree.query_ball_point(points[start:start + 200000], spacing, workers=-1), start):
            if keep[i]:
                keep[near] = False
                keep[i] = True
    return points[keep]


def errors(cloud, scan, region, box, plane):
    """Distances cloud -> scan and scan -> cloud for all points that count. region: True where the scanner measured, in
    cubes of 1 mm from the corner box[0]. plane: the table."""
    cloud = thin_out(cloud)
    cube = np.round(cloud - box[0]).astype(int)
    inside = ((cube >= 0) & (cube < region.shape)).all(1)
    inside[inside] = region[tuple(cube[inside].T)]
    above = scan @ plane[:3] + plane[3] > 0
    to_scan = cKDTree(scan).query(cloud[inside], workers=-1)[0]
    to_cloud = cKDTree(cloud).query(scan[above], workers=-1)[0]
    return cloud[inside], to_scan, scan[above], to_cloud


def read(path):
    return np.asarray(o3d.io.read_point_cloud(str(path)).points)


def picture(points, off, cloud, plane, size=(620, 480), mm=0.58):
    """The points as seen from the middle camera, lit from beside it. cloud: the same surface with its normals."""
    normals = np.asarray(cloud.normals)[cKDTree(np.asarray(cloud.points)).query(points, workers=-1)[1]]
    P = np.loadtxt(DTU / "Calibration/cal18/pos_025.txt")
    back = -np.linalg.solve(P[:, :3], P[:, 3]) - np.median(points, 0)  # axes of the picture: back, right, up
    back /= np.linalg.norm(back)
    right = np.cross(plane[:3], back)
    right /= np.linalg.norm(right)
    up = np.cross(back, right)
    x = points - np.median(points, 0)
    u, v = (size[0] / 2 + x @ right / mm).astype(int), (0.56 * size[1] - x @ up / mm).astype(int)
    seen = np.flatnonzero((u >= 0) & (u < size[0]) & (v >= 0) & (v < size[1]) & (normals @ back > 0))
    seen = seen[np.argsort(x[seen] @ back)]  # near points are drawn over far ones
    light = 0.35 + 0.65 * np.clip(normals[seen] @ (0.75 * back + 0.35 * right + 0.5 * up), 0, 1)
    bad = np.clip(off[seen], 0, 1)[:, None]
    image = np.full((size[1], size[0], 3), 255, np.uint8)
    image[v[seen], u[seen]] = np.clip(((1 - bad) * [205, 205, 205] + bad * [36, 102, 231]) * light[:, None], 0, 255)  # BGR
    return image


if __name__ == "__main__":
    print("object  method        accuracy: mean  median   completeness: mean  median   mean of both   within 0.5 mm: right, found")
    pictures = []
    for obj in (1, 6):
        scan = read(DTU / f"Points/stl/stl{obj:03d}_total.ply")
        mask = loadmat(DTU / f"ObsMask/ObsMask{obj}_10.mat")
        plane = loadmat(DTU / f"ObsMask/Plane{obj}.mat")["P"].ravel()
        clouds = {p.stem.rsplit("_", 1)[0]: p for p in sorted(OUT.glob(f"*_{obj}.ply"))}
        clouds |= {name: DTU / f"Points/{name}/{name}{obj:03d}_l3.ply" for name in ("furu", "tola")}
        for name, path in clouds.items():
            points, to_scan, _, to_cloud = errors(read(path), scan, mask["ObsMask"].astype(bool), mask["BB"].astype(float), plane)
            a, c = to_scan[to_scan < FAR], to_cloud[to_cloud < FAR]
            print(f"{obj:6d}  {name:12s} {a.mean():14.3f} {np.median(a):7.3f} {c.mean():20.3f} {np.median(c):7.3f} "
                  f"{(a.mean() + c.mean()) / 2:14.3f} {100 * (to_scan < 0.5).mean():20.1f} % {100 * (to_cloud < 0.5).mean():5.1f} %", flush=True)
            if name == "own":
                pictures.append(picture(points, to_scan, o3d.io.read_point_cloud(str(path)), plane))
    cv2.imwrite(str(DATA.parent / "docs/dtu.png"), np.hstack(pictures))
