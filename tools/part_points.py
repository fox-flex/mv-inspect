"""Follow the texture on a part from photo to photo.

    python tools/part_points.py atb1_bar-16mm/pose-a 14 54

The two numbers are the part's radius and height in mm, seen from the turntable's centre. Needs rig.json from a
first run of build/calibrate. SIFT features are matched between neighbouring photos, matches that contradict the
rig are dropped, and the rest are chained: one point, seen in many photos. Output: part_obs.txt (camera step id u v).
"""
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from functools import partial

import cv2
import numpy as np

from table_map import DATA, H, W, load_photo


class Camera:
    """One photo's camera: x -> R x + t, then the lens."""

    def __init__(self, rig, c, s):
        (Rc, tc), (Rs, ts) = ((cv2.Rodrigues(np.array(p[:3]))[0], np.array(p[3:])) for p in (rig["camera"][c], rig["step"][s]))
        self.R, self.t = Rc @ Rs, Rc @ ts + tc
        f, cx, cy, k1, k2 = rig["lens"][c]
        du, dv = rig["shake"][c][s]
        self.K, self.lens = np.array([[f, 0, cx + du], [0, f, cy + dv], [0, 0, 1]]), np.array([k1, k2, 0, 0])

    def project(self, pts):
        return cv2.projectPoints(pts, cv2.Rodrigues(self.R)[0], self.t, self.K, self.lens)[0][:, 0]

    def rays(self, uv):
        """x, y of the viewing rays at distance 1, lens distortion removed."""
        return cv2.undistortPoints(uv[:, None], self.K, self.lens)[:, 0]


def features(scan, rig, radius, height, photo):
    """SIFT features inside the outline of a cylinder around the part."""
    c, s = photo
    cam = Camera(rig, c, s)
    a = np.linspace(0, 2 * np.pi, 24)
    outline = cam.project(np.concatenate([np.c_[radius * np.cos(a), radius * np.sin(a), 0 * a + z] for z in (0, height)]))
    x0, y0 = np.maximum(outline.min(0) - 10, 0).astype(int)
    x1, y1 = np.minimum(outline.max(0) + 10, [W, H]).astype(int)
    img = cv2.createCLAHE(3, (8, 8)).apply(load_photo(scan, (c + 1, s))[y0:y1, x0:x1])  # bring out faint texture
    mask = np.zeros_like(img)
    cv2.fillConvexPoly(mask, cv2.convexHull((outline - [x0, y0]).astype(np.int32)), 255)
    keys, desc = cv2.SIFT_create(3000, contrastThreshold=0.02).detectAndCompute(img, mask)
    uv = np.array([k.pt for k in keys]) + [x0, y0]
    return uv, np.sqrt(desc / desc.sum(1, keepdims=True))  # RootSIFT: compares better than plain SIFT


def match(rig, job):
    """Pairs of features in two photos that look alike and whose viewing rays meet."""
    (pa, uva, da), (pb, uvb, db) = job
    near = cv2.BFMatcher().knnMatch(da, db, k=2)
    m = np.array([(a.queryIdx, a.trainIdx) for a, b in near if a.distance < 0.8 * b.distance]).reshape(-1, 2)
    if not len(m):
        return m
    A, B = Camera(rig, *pa), Camera(rig, *pb)
    R, t = B.R @ A.R.T, B.t - B.R @ A.R.T @ A.t
    line = np.c_[A.rays(uva[m[:, 0]]), np.ones(len(m))] @ (np.cross(np.eye(3), -t) @ R).T  # epipolar lines in photo b
    x = np.c_[B.rays(uvb[m[:, 1]]), np.ones(len(m))]
    off = np.abs((x * line).sum(1)) / np.hypot(line[:, 0], line[:, 1]) * B.K[0, 0]  # in pixels
    return m[off < 6]


def chain(uv, pairs):
    """Join matches into points seen in many photos. Points with two places in one photo are mistakes."""
    start = dict(zip(uv, np.cumsum([0] + [len(p) for p in uv.values()])))
    parent = np.arange(sum(len(p) for p in uv.values()))

    def root(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    for a, b, m in pairs:
        for i, j in m:
            parent[root(start[a] + i)] = root(start[b] + j)
    groups = {}
    for photo in uv:
        for i in range(len(uv[photo])):
            groups.setdefault(root(start[photo] + i), []).append((photo, i))
    return [g for g in groups.values() if len(g) >= 4 and len({photo for photo, _ in g}) == len(g)]


if __name__ == "__main__":
    scan, radius, height = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
    rig = json.loads((DATA / f"out/{scan}/rig.json").read_text())
    photos = [(c, s) for c in range(5) for s in range(72)]
    with ProcessPoolExecutor(12) as pool:
        found = dict(zip(photos, pool.map(partial(features, scan, rig, radius, height), photos, chunksize=6)))
        # Neighbours: the same camera 5, 10 and 20 degrees on, and the next camera up at nearly the same angle.
        pairs = [((c, s), (c, (s + d) % 72)) for c, s in photos for d in (1, 2, 4)]
        pairs += [((c, s), (c + 1, (s + d) % 72)) for c, s in photos if c < 4 for d in (-1, 0, 1)]
        matches = pool.map(partial(match, rig), [((a, *found[a]), (b, *found[b])) for a, b in pairs], chunksize=20)
        tracks = chain({p: uv for p, (uv, _) in found.items()}, [(a, b, m) for (a, b), m in zip(pairs, matches)])
    several = sum(len({c for (c, _), _ in t}) > 1 for t in tracks)
    print(f"{len(tracks)} points on the part, {several} of them seen by several cameras")
    with open(DATA / f"out/{scan}/part_obs.txt", "w") as out:
        for n, track in enumerate(tracks):
            for (c, s), i in track:
                u, v = found[c, s][0][i]
                out.write(f"{c + 1} {s} {n} {u:.3f} {v:.3f}\n")
