"""The full length of the steel bar from two scans, without the turntable.

    python tools/full_length.py atb1_bar-16mm pose-a pose-b

A camera never sees the end a part stands on, so build/measure takes the turntable's surface beside it instead. This tool
checks how good that is: in the second scan the bar stands upside down and shows its other end, and the texture on its four
long sides joins the two scans. Needs rig.json and dense.ply of both. All coordinates are those of the CAD model, a block
along z.
"""
import json
import sys

import cv2
import numpy as np
import open3d as o3d

from deviation import align
from mesh import TABLE
from part_points import Camera
from table_map import DATA, load_photo

PX = 0.04       # mm per pixel in the pictures of the sides
MARGIN = 2.0    # mm to stay away from edges and bevels


class Scan:
    def __init__(self, name, cad_file):
        folder = DATA / "out" / name
        cloud = o3d.io.read_point_cloud(str(folder / "dense.ply"))
        points, normals = np.asarray(cloud.points), np.asarray(cloud.normals)
        part = points[:, 2] > TABLE
        self.name, self.rig = name, json.loads((folder / "rig.json").read_text())
        self.pose = align(points[part], cad_file, folder)
        self.points = points[part] @ self.pose[:3, :3].T + self.pose[:3, 3]
        self.normals = normals[part] @ self.pose[:3, :3].T
        self.upright = int(self.pose[2, 2] > 0)

    def half_turn(self, box):
        turn = np.diag([-1.0, -1, 1, 1])
        turn[:2, 3] = (box[0] + box[1])[:2]
        self.pose = turn @ self.pose
        self.points = self.points * [-1, -1, 1] + turn[:3, 3]
        self.normals = self.normals * [-1, -1, 1]

    def upper_end(self, box):
        """z of the end that points up, in the middle of the bar."""
        x, y, z = self.points.T
        k = np.abs(z - box[self.upright][2]) < 0.8
        k &= (self.normals[:, 2] > 0.95) if self.upright else (self.normals[:, 2] < -0.95)
        for c, axis in ((x, 0), (y, 1)):
            k &= (c > box[0][axis] + MARGIN) & (c < box[1][axis] - MARGIN)
        A = np.c_[x - box[:, 0].mean(), y - box[:, 1].mean(), np.ones(len(x))]
        for _ in range(10):  # leave out what is far from the bulk
            fit = np.linalg.lstsq(A[k], z[k], rcond=None)[0]
            off = np.abs(z - A @ fit)
            k &= off < max(2.5 * 1.4826 * np.median(off[k]), 0.02)
        return fit[2]

    def side(self, box, axis, high):
        """Picture of one long side: rows along z, brightness without slow changes."""
        other = 1 - axis
        z = np.arange(box[0][2] + MARGIN, box[1][2] - MARGIN, PX)
        u = np.arange(box[0][other] + 1, box[1][other] - 1, PX)
        x = np.empty((len(z), len(u), 3))
        x[..., axis], x[..., other], x[..., 2] = box[high][axis], u, z[:, None]
        x = ((x - self.pose[:3, 3]) @ self.pose[:3, :3]).astype(np.float64)  # onto the turntable
        out = self.pose[axis, :3] * (1 if high else -1)
        cameras = {(c, s): Camera(self.rig, c, s) for c in (0, 1) for s in range(72)}
        middle = x.reshape(-1, 3).mean(0)

        def facing(cam):
            sight = -cam.R.T @ cam.t - middle
            return sight @ out / np.linalg.norm(sight)

        pictures = []
        for photo in sorted(cameras, key=lambda p: -facing(cameras[p]))[:5]:  # the five photos that see it most directly
            where = cameras[photo].project(x.reshape(-1, 3)).reshape(len(z), len(u), 2).astype(np.float32)
            pictures.append(cv2.remap(load_photo(self.name, (photo[0] + 1, photo[1])).astype(np.float32), where, None, cv2.INTER_CUBIC))
        picture = np.mean(pictures, 0)
        return picture - cv2.GaussianBlur(picture, (0, 0), 12)


def shift(a, b):
    """How many rows further down picture a shows the same texture than picture b, and how well they match (1: the same)."""
    border = len(a) // 20
    score = cv2.matchTemplate(b.astype(np.float32), a[border:-border, 15:-15].astype(np.float32), cv2.TM_CCOEFF_NORMED)
    row, column = np.unravel_index(score.argmax(), score.shape)
    row = np.clip(row, 1, len(score) - 2)
    before, best, after = score[row - 1:row + 2, column]
    return border - (row + (before - after) / (2 * (before - 2 * best + after))), best


if __name__ == "__main__":
    obj, *names = sys.argv[1:]
    cad_file = DATA / f"moad/{obj}/cad/{obj.split('_', 1)[1]}_cad.stl"
    corners = np.asarray(o3d.io.read_triangle_mesh(str(cad_file)).vertices)
    box = np.array([corners.min(0), corners.max(0)])
    first, second = (Scan(f"{obj}/{name}", cad_file) for name in names)
    if first.upright == second.upright:
        sys.exit("both scans show the same end")
    sides = [(axis, high) for axis in (0, 1) for high in (0, 1)]
    joined = [shift(first.side(box, *s), second.side(box, *s)) for s in sides]
    if min(match for _, match in joined) < 0.4:  # the bar looks the same after half a turn, but its texture does not
        second.half_turn(box)
        joined = [shift(first.side(box, *s), second.side(box, *s)) for s in sides]
    apart = first.upper_end(box) - second.upper_end(box)
    lengths = [abs(apart - rows * PX) for rows, _ in joined]
    for (axis, high), length, (_, match) in zip(sides, lengths, joined):
        print(f"side {'xy'[axis]} = {box[high][axis]:.0f} mm: length {length:.3f} mm, match of the texture {match:.2f}")
    if min(match for _, match in joined) < 0.4:
        sys.exit("the texture of the two scans does not match")
    print(f"length {np.mean(lengths):.3f} mm, standard deviation between the sides {np.std(lengths, ddof=1):.3f} mm")
