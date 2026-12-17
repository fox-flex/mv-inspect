"""The dense reconstruction with OpenMVS instead of build/dense and tools/mesh.py.

    python tools/openmvs.py atb1_bar-16mm/pose-a 14 54 ../openmvs

Radius and height of the part in mm, then the folder with the OpenMVS programs from
https://github.com/cdcseacave/openMVS/releases. They are run as separate programs and are not part of this project
(their licence is AGPL). OpenMVS gets the same 120 photos, camera poses and resolution as build/dense. Its settings
are the defaults, except for the region of interest (see below). Output in data/out/<scan>: dense_openmvs.ply and
mesh_openmvs.ply, in mm.
"""
import json
import shutil
import subprocess
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from functools import partial
from pathlib import Path

import cv2
import numpy as np
import open3d as o3d

from mesh import TABLE
from part_points import Camera
from table_map import DATA, load_photo

SCALE = 0.5   # as in apps/dense.cpp
AROUND = 60   # mm: the photos are cut out this far around the centre, so that turntable points are visible as well


def cut_out(scan, rig, height, folder, photo):
    """Save the part of a photo around the part, without lens distortion. Returns its size and camera matrix."""
    c, s = photo
    cam = Camera(rig, c, s)
    a = np.linspace(0, 2 * np.pi, 32)
    outline = np.concatenate([np.c_[AROUND * np.cos(a), AROUND * np.sin(a), 0 * a + z] for z in (0, height)])
    x = (outline @ cam.R.T + cam.t) @ cam.K.T
    uv = x[:, :2] / x[:, 2:]
    x0, y0 = np.maximum(uv.min(0), 0).astype(int)
    w, h = (np.minimum(uv.max(0), [5999, 3999]).astype(int) - [x0, y0]) // 2 * 2
    K = cam.K - [[0, 0, x0], [0, 0, y0], [0, 0, 0]]
    straight = cv2.initUndistortRectifyMap(cam.K, cam.lens, None, K, (int(w), int(h)), cv2.CV_32FC1)
    img = cv2.remap(load_photo(scan, (c + 1, s)), *straight, cv2.INTER_CUBIC)
    cv2.imwrite(str(folder / name(photo)), cv2.resize(img, None, fx=SCALE, fy=SCALE, interpolation=cv2.INTER_AREA))
    K[:2] *= SCALE  # from here on, pixels are counted from their corner, as COLMAP does
    K[:2, 2] += SCALE / 2
    return int(w * SCALE), int(h * SCALE), K


def name(photo):
    return f"cam{photo[0] + 1}_{photo[1]:02d}.png"


def quaternion(R):
    r = cv2.Rodrigues(R)[0][:, 0]
    a = np.linalg.norm(r)
    return np.r_[np.cos(a / 2), np.sin(a / 2) * r / a]


def write_colmap(folder, cameras, points, seen):
    """Cameras as a COLMAP model, which OpenMVS can read. cameras: (photo's file name, width, height, K, R, t), with pixels
    counted from their corner. Some points tell OpenMVS which photos overlap. seen: for each camera, the points it sees."""
    tracks = {}
    with open(folder / "cameras.txt", "w") as cams, open(folder / "images.txt", "w") as imgs:
        for n, ((file, w, h, K, R, t), here) in enumerate(zip(cameras, seen), 1):
            x = (points[here] @ R.T + t) @ K.T
            uv = x[:, :2] / x[:, 2:]
            inside = ((uv > 1) & (uv < [w - 1, h - 1])).all(1)
            here, uv = np.asarray(here)[inside], uv[inside]
            for k, i in enumerate(here):
                tracks.setdefault(i, []).append((n, k))
            print(n, "PINHOLE", w, h, K[0, 0], K[1, 1], K[0, 2], K[1, 2], file=cams)
            print(n, *quaternion(R), *t, n, file, file=imgs)
            print(*(f"{u:.3f} {v:.3f} {i + 1}" for i, (u, v) in zip(here, uv)), file=imgs)
    with open(folder / "points3D.txt", "w") as out:
        for i, track in tracks.items():
            if len(track) > 2:
                print(i + 1, *points[i], 128, 128, 128, 0.5, *(f"{n} {k}" for n, k in track), file=out)


def run(work, program, *args):
    start = time.time()
    log = subprocess.run([program, "-w", work, *args], capture_output=True, text=True)
    (work / f"{program.name}.txt").write_text(log.stdout + log.stderr)
    if log.returncode:
        sys.exit(f"{program.name} failed, see {work / program.name}.txt")
    print(f"{program.name}: {time.time() - start:.0f} s", flush=True)


def empty_folder(work):
    shutil.rmtree(work, ignore_errors=True)
    (work / "images").mkdir(parents=True)
    (work / "sparse").mkdir()


if __name__ == "__main__":
    scan, radius, height, programs = sys.argv[1], float(sys.argv[2]), float(sys.argv[3]), Path(sys.argv[4]).resolve()
    rig = json.loads((DATA / f"out/{scan}/rig.json").read_text())
    work = DATA / f"out/{scan}/openmvs"
    empty_folder(work)
    photos = [(c, s) for c in range(5) for s in range(0, 72, 3)]
    with ProcessPoolExecutor(10) as pool:
        cut = list(pool.map(partial(cut_out, scan, rig, height, work / "images"), photos))
    cameras = []
    for photo, (w, h, K) in zip(photos, cut):
        cam = Camera(rig, *photo)
        cameras.append((name(photo), w, h, K, cam.R, cam.t))
    points, seen = np.loadtxt(DATA / f"out/{scan}/points3d.txt"), {photo: [] for photo in photos}  # the solved turntable points
    for c, s, i in np.loadtxt(DATA / f"out/{scan}/obs.txt")[:, :3].astype(int):
        if (c - 1, s) in seen:
            seen[c - 1, s].append(i)
    write_colmap(work / "sparse", cameras, points, seen.values())

    run(work, programs / "InterfaceCOLMAP", "-i", ".", "-o", "scene.mvs", "--image-folder", "images/")
    # The solved points all lie on the turntable. By default, OpenMVS takes them for the whole scene and cuts away
    # everything more than a millimetre above it, which is the part. Resolution level 0: no further scaling down.
    whole = ["--estimate-roi", "0", "--crop-to-roi", "0"]
    run(work, programs / "DensifyPointCloud", "scene.mvs", "--resolution-level", "0", *whole)
    run(work, programs / "ReconstructMesh", "scene_dense.mvs", "-p", "scene_dense.ply", "--crop-to-roi", "0")
    run(work, programs / "RefineMesh", "scene_dense.mvs", "-m", "scene_dense_mesh.ply", "--resolution-level", "0")

    # Only the part, as for our own results: no turntable, nothing outside the cylinder.
    cloud = o3d.io.read_point_cloud(str(work / "scene_dense.ply"))
    x = np.asarray(cloud.points)
    cloud = cloud.select_by_index(np.nonzero((np.hypot(x[:, 0], x[:, 1]) < radius) & (x[:, 2] < height))[0])
    o3d.io.write_point_cloud(str(work.parent / "dense_openmvs.ply"), cloud)
    mesh = o3d.io.read_triangle_mesh(str(work / "scene_dense_refine.ply"))
    x = np.asarray(mesh.vertices)
    mesh.remove_vertices_by_mask((np.hypot(x[:, 0], x[:, 1]) > radius) | (x[:, 2] < TABLE) | (x[:, 2] > height))
    mesh.compute_vertex_normals()
    o3d.io.write_triangle_mesh(str(work.parent / "mesh_openmvs.ply"), mesh)
    print(f"{len(cloud.points)} points in dense_openmvs.ply; mesh: {len(mesh.triangles)} triangles, "
          f"{mesh.get_surface_area():.0f} mm2 of surface")
    for depth_map in work.glob("*.dmap"):  # 3 GB per part
        depth_map.unlink()
