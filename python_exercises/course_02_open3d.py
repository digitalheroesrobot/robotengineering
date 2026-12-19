"""Course 2 Open3D crash-course exercises.

Install: python -m pip install open3d numpy
Run:     python python_exercises/course_02_open3d.py

The examples are synthetic and do not access robot hardware or open GUI windows.
All distances are in meters.
"""

from __future__ import annotations

import numpy as np
import open3d as o3d


def make_cube_corner_cloud(side: float = 0.1) -> o3d.geometry.PointCloud:
    """Create an eight-point cloud containing the corners of a cube."""
    if side <= 0:
        raise ValueError("side must be positive")
    points = np.array(
        [[x, y, z] for x in (0.0, side)
         for y in (0.0, side) for z in (0.0, side)],
        dtype=np.float64,
    )
    cloud = o3d.geometry.PointCloud()
    cloud.points = o3d.utility.Vector3dVector(points)
    return cloud


def make_plane_with_noise(
    rows: int = 20, columns: int = 20, noise_sigma: float = 0.0005
) -> o3d.geometry.PointCloud:
    """Create a sampled horizontal plane with small Gaussian Z noise."""
    if rows < 2 or columns < 2 or noise_sigma < 0:
        raise ValueError("invalid plane dimensions or noise_sigma")
    x, y = np.meshgrid(
        np.linspace(0.0, 0.2, columns),
        np.linspace(0.0, 0.2, rows),
    )
    rng = np.random.default_rng(7)
    z = rng.normal(0.0, noise_sigma, size=x.shape)
    points = np.column_stack((x.ravel(), y.ravel(), z.ravel()))
    cloud = o3d.geometry.PointCloud()
    cloud.points = o3d.utility.Vector3dVector(points)
    return cloud


def transform_cloud(
    cloud: o3d.geometry.PointCloud, transform: np.ndarray
) -> o3d.geometry.PointCloud:
    """Return a transformed copy; transform maps source coordinates to target."""
    matrix = np.asarray(transform, dtype=np.float64)
    if matrix.shape != (4, 4):
        raise ValueError("transform must have shape (4, 4)")
    if not np.allclose(matrix[3], [0.0, 0.0, 0.0, 1.0]):
        raise ValueError("transform must be homogeneous")
    rotation = matrix[:3, :3]
    if not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-6):
        raise ValueError("rotation block must be orthonormal")
    if not np.isclose(np.linalg.det(rotation), 1.0, atol=1e-6):
        raise ValueError("rotation block must have determinant +1")
    result = o3d.geometry.PointCloud(cloud)
    result.transform(matrix)
    return result


def make_colored_box() -> o3d.geometry.TriangleMesh:
    """Create a 100 mm cube mesh with vertex normals."""
    mesh = o3d.geometry.TriangleMesh.create_box(0.1, 0.1, 0.1)
    mesh.compute_vertex_normals()
    return mesh


def main() -> None:
    print("1. Create and inspect a point cloud")
    cube = make_cube_corner_cloud()
    print("   points:", len(cube.points))
    print("   min:", cube.get_min_bound())
    print("   max:", cube.get_max_bound())

    print("\n2. Voxel downsampling")
    dense = make_plane_with_noise()
    reduced = dense.voxel_down_sample(voxel_size=0.01)
    print("   before:", len(dense.points), "after:", len(reduced.points))

    print("\n3. Statistical outlier removal")
    filtered, indices = dense.remove_statistical_outlier(
        nb_neighbors=20, std_ratio=2.0
    )
    print("   retained:", len(filtered.points), "indices:", len(indices))

    print("\n4. Estimate surface normals")
    filtered.estimate_normals(
        search_param=o3d.geometry.KDTreeSearchParamHybrid(
            radius=0.03, max_nn=30
        )
    )
    print("   normals estimated:", len(filtered.normals))

    print("\n5. RANSAC plane segmentation")
    model, inliers = dense.segment_plane(
        distance_threshold=0.002, ransac_n=3, num_iterations=200
    )
    print("   plane [a, b, c, d]:", np.round(model, 6))
    print("   inliers:", len(inliers))

    print("\n6. DBSCAN clustering")
    labels = np.asarray(
        dense.cluster_dbscan(eps=0.015, min_points=5, print_progress=False)
    )
    print("   cluster labels:", sorted(set(labels.tolist())))

    print("\n7. Axis-aligned and oriented bounding boxes")
    print("   AABB extent:", cube.get_axis_aligned_bounding_box().get_extent())
    print("   OBB extent:", cube.get_oriented_bounding_box().extent)

    print("\n8. Transform points from camera frame into world frame")
    T_world_camera = np.eye(4)
    T_world_camera[:3, 3] = [0.4, -0.2, 0.8]
    world_cloud = transform_cloud(cube, T_world_camera)
    print("   camera min:", cube.get_min_bound())
    print("   world min:", world_cloud.get_min_bound())

    print("\n9. Inspect a triangle mesh")
    mesh = make_colored_box()
    print("   vertices:", len(mesh.vertices))
    print("   triangles:", len(mesh.triangles))
    print("   dimensions:", mesh.get_max_bound() - mesh.get_min_bound())

    print("\nCompleted. No visualization window was opened.")


if __name__ == "__main__":
    main()
