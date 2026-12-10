"""Turn the dense cloud of a part into a mesh.

    python tools/mesh.py atb1_bar-16mm/pose-a

Reads dense.ply (from build/dense) and writes mesh.ply, in mm. Surface is only kept where there are points: places the
photos say nothing about, such as the underside, stay open instead of being filled with a guess.
"""
import sys

import numpy as np
import open3d as o3d

from table_map import DATA

TABLE = 0.5   # mm: everything below is the turntable, not the part
GAP = 0.4     # mm: farther from the nearest point, the surface is a guess


def make_mesh(cloud):
    cloud = cloud.select_by_index(np.nonzero(np.asarray(cloud.points)[:, 2] > TABLE)[0])
    piece = np.asarray(cloud.cluster_dbscan(eps=2 * GAP, min_points=20))  # stray points form small pieces of their own
    keep = [i for i in range(piece.max() + 1) if (piece == i).sum() > 0.01 * len(piece)]
    cloud = cloud.select_by_index(np.nonzero(np.isin(piece, keep))[0])

    # One thread: with several, Open3D's Poisson solver sometimes aborts ("failed to close loop").
    mesh, _ = o3d.geometry.TriangleMesh.create_from_point_cloud_poisson(cloud, depth=9, n_threads=1)
    vertices = o3d.geometry.PointCloud(mesh.vertices)
    guess = np.asarray(vertices.compute_point_cloud_distance(cloud)) > GAP
    mesh.remove_vertices_by_mask(guess | (np.asarray(mesh.vertices)[:, 2] < TABLE))
    mesh.compute_vertex_normals()
    return mesh


if __name__ == "__main__":
    folder = DATA / "out" / sys.argv[1]
    mesh = make_mesh(o3d.io.read_point_cloud(str(folder / "dense.ply")))
    o3d.io.write_triangle_mesh(str(folder / "mesh.ply"), mesh)
    print(f"{len(mesh.vertices)} vertices, {len(mesh.triangles)} triangles, {mesh.get_surface_area():.0f} mm2 of surface")
