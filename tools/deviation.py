"""Compare measured meshes of a part with its CAD model.

    python tools/deviation.py atb1_bar-16mm/pose-a

Every mesh is first lined up with the CAD model (build/align). Then two questions are answered separately, because a mesh
can be exact but full of holes, or complete but wrong:

    accuracy      how far is the mesh from the CAD surface?
    completeness  how much of the CAD surface has mesh within 0.2 mm? (without the underside, which no camera sees)

Compared are our mesh, the one from OpenMVS if tools/openmvs.py has been run, and the one that comes with MOADv2.
Output: a table, and deviation.ply, our mesh in the CAD model's coordinates, coloured from blue (0.2 mm too low) over
white to red (0.2 mm too high).
"""
import subprocess
import sys

import numpy as np
import open3d as o3d

from mesh import TABLE
from table_map import DATA

NEAR = 0.2  # mm


def align(points, cad_file, folder):
    """4 x 4 matrix from the measured part to the CAD model."""
    np.savetxt(folder / "align_points.txt", points, fmt="%.4f")
    subprocess.run([DATA.parent / "build/align", folder / "align_points.txt", cad_file, folder / "align_pose.txt"],
                   check=True, capture_output=True)
    pose = np.loadtxt(folder / "align_pose.txt")
    for name in ("align_points.txt", "align_pose.txt"):
        (folder / name).unlink()
    return pose


def moad_mesh(obj):
    """The detailed mesh of MOADv2. It has no unit; the simplified copy next to it is in metres and gives the scale."""
    fused = DATA / "moad" / obj / "fused"
    mesh = o3d.io.read_triangle_mesh(str(fused / f"{obj.split('_', 1)[1]}_mesh.ply"))
    copy = o3d.io.read_triangle_mesh(str(fused / "obj/fused_model.obj"))
    size = [np.asarray(m.sample_points_uniformly(100000).points).std(0) for m in (mesh, copy)]
    mesh.scale(1000 * np.linalg.norm(size[1]) / np.linalg.norm(size[0]), (0, 0, 0))
    return mesh.translate((0, 0, -np.asarray(mesh.vertices)[:, 2].min()))


def distance(cad):
    """A function that gives the signed distance of points to the CAD surface, positive outside."""
    scene = o3d.t.geometry.RaycastingScene()
    scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(cad))

    def signed(points):
        q = o3d.core.Tensor(np.asarray(points, np.float32))
        near = scene.compute_closest_points(q)
        off = np.asarray(points) - near["points"].numpy()
        outside = (off * near["primitive_normals"].numpy()).sum(1) >= 0
        return np.where(outside, 1, -1) * np.linalg.norm(off, axis=1)

    return signed


def compare(mesh, cad, cad_file, folder):
    """Returns the pose, signed distances of points on the mesh, and the share of the CAD surface that is covered."""
    points = np.asarray(mesh.sample_points_uniformly(200000).points)
    points = points[points[:, 2] > TABLE]
    pose = align(points, cad_file, folder)
    off = distance(cad)(points @ pose[:3, :3].T + pose[:3, 3])
    surface = np.asarray(cad.sample_points_uniformly(200000).points)
    standing = (surface - pose[:3, 3]) @ pose[:3, :3]  # the CAD model as it stands on the turntable
    seen = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(standing[standing[:, 2] > 2 * TABLE]))
    gap = np.asarray(seen.compute_point_cloud_distance(o3d.geometry.PointCloud(o3d.utility.Vector3dVector(points))))
    return pose, off, (gap < NEAR).mean()


def colour(off):
    """Blue for too low, white for exact, red for too high."""
    t = np.clip(off / NEAR, -1, 1)[:, None]
    white, red, blue = np.array([0.95, 0.95, 0.95]), np.array([0.80, 0.10, 0.10]), np.array([0.10, 0.25, 0.80])
    return white + np.abs(t) * (np.where(t > 0, red, blue) - white)


if __name__ == "__main__":
    o3d.utility.random.seed(0)  # the same sample points, and so the same numbers, every time
    scan = sys.argv[1]
    obj, folder = scan.split("/")[0], DATA / "out" / scan
    cad_file = DATA / f"moad/{obj}/cad/{obj.split('_', 1)[1]}_cad.stl"
    cad = o3d.io.read_triangle_mesh(str(cad_file)).remove_duplicated_vertices()
    meshes = {"own code": o3d.io.read_triangle_mesh(str(folder / "mesh.ply"))}
    if (folder / "mesh_openmvs.ply").exists():
        meshes["OpenMVS"] = o3d.io.read_triangle_mesh(str(folder / "mesh_openmvs.ply"))
    meshes["MOADv2's mesh"] = moad_mesh(obj)

    print(f"{obj}: distance to the CAD surface in mm, and share of the CAD surface that is covered")
    print(f"{'':15s} median   90 %   99 %   mean offset   covered")
    for name, mesh in meshes.items():
        pose, off, covered = compare(mesh, cad, cad_file, folder)
        a = np.abs(off)
        print(f"{name:15s} {np.median(a):6.3f} {np.percentile(a, 90):6.3f} {np.percentile(a, 99):6.3f}   {off.mean():+11.3f}"
              f"   {100 * covered:5.0f} %")
        if name == "own code":
            mesh.transform(pose)
            mesh.vertex_colors = o3d.utility.Vector3dVector(colour(distance(cad)(np.asarray(mesh.vertices))))
            o3d.io.write_triangle_mesh(str(folder / "deviation.ply"), mesh)
            np.savetxt(folder / "cad_from_part.txt", pose)
