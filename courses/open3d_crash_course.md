# Course 2: Open3D Crash Course for Robotics

## Learning objectives

By the end of this crash course, you should be able to:

- Explain what a point cloud and a triangle mesh represent.
- Load, inspect, visualize, and save 3D geometry with Open3D.
- Clean and downsample a point clouds while preserving useful shape information.
- Estimate surface normals and segment simple geometric structures.
- Register two point clouds and interpret the transformation.
- Measure distances and compute axis-aligned and oriented bounding boxes.
- Connect 3D perception results to robot frames, TCP paths, and collision models.

## 1. What is Open3D?

[Open3D](https://www.open3d.org/) is an open-source Python library for 3D data processing. It provides tools for point clouds, triangle meshes, visualization, registration, surface geometry, and 3D machine-learning workflows.

In robotics, a depth camera or 3D scanner may produce a point cloud of a product or work cell. Open3D can help inspect and process that data before downstream perception, calibration, planning, or simulation.

Open3D is not an inverse-kinematics solver or a motion planner. A cleaned point cloud does not automatically become a safe collision model or an executable robot trajectory.

## 2. Install and verify

Use a Python environment compatible with the Open3D release you install:

```bash
python -m pip install --upgrade pip
python -m pip install open3d numpy
python -c "import open3d as o3d; print(o3d.__version__)"
```

If you use a virtual environment:

```bash
python -m venv .venv-open3d
source .venv-open3d/bin/activate
python -m pip install open3d numpy
```

On systems without a graphical desktop, use the non-visual processing examples first. Visualization windows require a working graphics/display environment.

## 3. The two main 3D data types

### Point cloud

A point cloud is a set of sampled 3D points:

[
P = \{p_i \mid p_i \in \mathbb{R}^3\}
]

Each point may also have color, a normal vector, or other attributes. A point cloud does not inherently define a continuous surface.

### Triangle mesh

A triangle mesh contains vertices and triangular faces. It represents a connected surface and can carry vertex normals and colors.

Use point clouds for raw depth measurements and sampling-based perception. Use meshes when surface connectivity, CAD-like geometry, or surface-based processing is required.

## 4. Create and inspect a point cloud

```python
import numpy as np
import open3d as o3d

points = np.array([
    [0.00, 0.00, 0.00],
    [0.10, 0.00, 0.00],
    [0.00, 0.10, 0.00],
    [0.10, 0.10, 0.02],
], dtype=np.float64)

cloud = o3d.geometry.PointCloud()
cloud.points = o3d.utility.Vector3dVector(points)

print("Point count:", len(cloud.points))
print("Bounds:", cloud.get_min_bound(), cloud.get_max_bound())
```

Coordinates have no meaning without units and a reference frame. For the exercises in this course, use meters and explicitly label the frame, such as `camera_depth_frame`, `product_frame`, or `robot1_base`.

## 5. Load, save, and visualize data

```python
import open3d as o3d

cloud = o3d.io.read_point_cloud("scan.ply")
if cloud.is_empty():
    raise RuntimeError("The point cloud is empty or could not be loaded")

print(cloud)
o3d.io.write_point_cloud("scan_copy.ply", cloud)

# Run only when a graphical display is available.
o3d.visualization.draw_geometries([cloud])
```

Common formats include PLY, PCD, XYZ, and others supported by the installed Open3D build. Check the return value of file-writing functions and inspect the loaded point count; a file existing on disk does not prove that it contains the expected geometry.

## 6. Downsample a point cloud

Voxel downsampling groups points into 3D grid cells and represents each occupied cell with a representative point.

```python
downsampled = cloud.voxel_down_sample(voxel_size=0.005)
print("Before:", len(cloud.points))
print("After:", len(downsampled.points))
```

A 5 mm voxel size is only an example. Choose the voxel size based on sensor noise, object size, smallest feature to preserve, and downstream accuracy requirements. Downsampling is not a substitute for measuring geometric error.

## 7. Remove outliers

Statistical outlier removal identifies points whose neighborhood distances are unusual:

```python
filtered, kept_indices = cloud.remove_statistical_outlier(
    nb_neighbors=20,
    std_ratio=2.0,
)
print("Kept:", len(filtered.points))
print("Removed:", len(cloud.points) - len(filtered.points))
```

Radius outlier removal is another option when a meaningful spatial neighborhood radius is known:

```python
filtered, kept_indices = cloud.remove_radius_outlier(
    nb_points=8,
    radius=0.02,
)
```

Aggressive filtering can remove valid edges, thin structures, and small product features. Compare before-and-after results.

## 8. Estimate surface normals

A normal estimates the local surface direction around a point. Normals are useful for visualization, surface analysis, and some registration methods.

```python
cloud.estimate_normals(
    search_param=o3d.geometry.KDTreeSearchParamHybrid(
        radius=0.03,
        max_nn=30,
    )
)
cloud.normalize_normals()
```

Normal direction can be ambiguous unless it is oriented consistently. Do not assume that every estimated normal points toward or away from the camera.

## 9. Segment a plane with RANSAC

A work table, conveyor, or fixture may be approximated by a plane:

[
ax + by + cz + d = 0
]

```python
plane_model, inlier_indices = cloud.segment_plane(
    distance_threshold=0.005,
    ransac_n=3,
    num_iterations=1000,
)
a, b, c, d = plane_model
plane = cloud.select_by_index(inlier_indices)
remaining = cloud.select_by_index(inlier_indices, invert=True)
print("Plane:", plane_model)
print("Plane points:", len(plane.points))
print("Remaining points:", len(remaining.points))
```

RANSAC is stochastic. Repeat with different thresholds and seeds if needed, and validate the fitted plane against the known work-cell geometry.

## 10. Cluster separate objects with DBSCAN

DBSCAN groups spatially dense points and labels noise points as `-1`:

```python
labels = np.asarray(
    cloud.cluster_dbscan(eps=0.02, min_points=10, print_progress=False)
)
cluster_ids = sorted(set(labels) - {-1})
print("Clusters:", cluster_ids)
print("Noise points:", int(np.count_nonzero(labels == -1)))
```

The parameters `eps` and `min_points` depend on point density and object scale. A cluster is not automatically a semantic object identity; additional geometric or learned classification may be needed.

## 11. Bounding boxes and geometric measurements

```python
aabb = cloud.get_axis_aligned_bounding_box()
obb = cloud.get_oriented_bounding_box()

print("AABB extent:", aabb.get_extent())
print("OBB center:", obb.get_center())
print("OBB rotation:", obb.R)
```

- An axis-aligned bounding box (AABB) is aligned with the coordinate axes.
- An oriented bounding box (OBB) can rotate to fit the point distribution.

Bounding boxes are useful for rough localization and broad-phase checks. They are not exact collision geometry and can be overly conservative.

## 12. Apply a coordinate transformation

Open3D uses 4×4 homogeneous transformations for rigid transforms:

[
{}^{A}T_{B} =
\begin{bmatrix}
{}^{A}R_{B} & {}^{A}t_{B} \\
0 & 1
\end{bmatrix}
]

The matrix converts coordinates expressed in frame B into frame A:

[
{}^{A}p = {}^{A}T_{B} {}^{B}p
]

```python
import numpy as np

T_world_camera = np.eye(4)
T_world_camera[:3, 3] = [0.4, -0.2, 0.8]  # meters

cloud_world = o3d.geometry.PointCloud(cloud)
cloud_world.transform(T_world_camera)
```

Only apply a transform when its direction and frame definitions are known. Do not apply a camera-to-world transform twice. For robot planning, transform the measured geometry into the same frame used by the robot's planning scene.

## 13. Point-cloud registration: align two scans

Registration estimates a rigid transform that aligns a source cloud to a target cloud. A common workflow is:

1. Downsample both clouds.
2. Estimate normals.
3. Compute local geometric features.
4. Obtain a coarse initial alignment.
5. Refine with ICP.
6. Inspect the fitness, inlier RMSE, and alignment visually.

A simple point-to-point ICP refinement, when a reasonable initial transform is already available:

```python
source = o3d.io.read_point_cloud("source.ply")
target = o3d.io.read_point_cloud("target.ply")
initial = np.eye(4)

result = o3d.pipelines.registration.registration_icp(
    source,
    target,
    max_correspondence_distance=0.02,
    init=initial,
    estimation_method=(
        o3d.pipelines.registration.TransformationEstimationPointToPoint()
    ),
)
print("Estimated source-to-target transform:\\n", result.transformation)
print("Fitness:", result.fitness)
print("Inlier RMSE:", result.inlier_rmse)
```

ICP is a local refinement method. A poor initial alignment, repeated geometry, partial overlap, or dynamic objects can produce a plausible-looking but incorrect result. Fitness and RMSE are diagnostics, not proof of correct calibration.

## 14. Triangle mesh basics

```python
mesh = o3d.io.read_triangle_mesh("product.stl")
if mesh.is_empty():
    raise RuntimeError("Mesh is empty or could not be loaded")

mesh.compute_vertex_normals()
print("Vertices:", len(mesh.vertices))
print("Triangles:", len(mesh.triangles))
print("Bounds:", mesh.get_min_bound(), mesh.get_max_bound())
```

STL files generally do not carry reliable physical units. Confirm whether the model is in meters, millimeters, or another unit before using it in a robot cell. A scale error of 1000× can invalidate every downstream measurement.

## 15. Apply Open3D to the robotic painting workflow

A practical perception-to-planning pipeline is:

1. Acquire a depth image or point cloud of the product and work cell.
2. Check the sensor frame, units, timestamp, and data quality.
3. Remove invalid points and carefully filter noise.
4. Segment the product or relevant surface.
5. Estimate or load the product pose in the World frame.
6. Transform geometry into the selected robot's planning frame.
7. Build an appropriately simplified collision representation.
8. Generate the painting path from CAD or validated surface geometry.
9. Use IK, motion planning, and collision checking to validate robot motion.

Open3D helps process and inspect 3D geometry. It does not replace calibrated camera-to-robot transforms, MoveIt collision checking, IK, trajectory validation, or the robot's safety system.

## 16. Hands-on exercises

1. Create a point cloud containing the eight corners of a 100 mm cube. Print its point count and bounds.
2. Load a PLY scan and report its point count and bounding-box dimensions in millimeters.
3. Compare voxel sizes of 2 mm, 5 mm, and 10 mm. Record the remaining point counts and which details disappear.
4. Apply statistical and radius outlier removal to the same scan. Compare what each filter removes.
5. Estimate normals and explain why their directions may be inconsistent.
6. Fit a plane to a scan of a flat table. Report the plane equation and residual threshold.
7. Cluster a scan containing two separated objects. Tune DBSCAN parameters and explain the noise label.
8. Compute AABB and OBB dimensions for a rotated box-shaped object.
9. Transform a camera-frame point cloud into the World frame using a supplied 4×4 matrix. Verify one point by hand.
10. Align two overlapping scans with ICP. Report fitness, inlier RMSE, and failure cases.
11. Load a product STL and verify its units and dimensions before applying any scale.
12. Propose a safe simplified collision representation for a painting cell and explain what geometric detail must be preserved.

## 17. Python lab

Run the accompanying script:

```bash
python python_exercises/course_02_open3d.py
```

Run its tests:

```bash
python -m unittest discover -s python_exercises -p 'test_course_02_open3d.py' -v
```

The script creates synthetic geometry and demonstrates point-cloud creation, voxel downsampling, outlier filtering, normal estimation, plane segmentation, clustering, bounding boxes, rigid transforms, and mesh inspection. It avoids opening visualization windows by default, making the numerical exercises suitable for headless environments.

## Key takeaways

- A point cloud is a set of samples; a mesh explicitly represents surface connectivity.
- Every 3D dataset needs known units and a coordinate frame.
- Filtering and downsampling change the data; measure whether the change is acceptable.
- Registration estimates alignment but does not guarantee calibration correctness.
- Perception geometry must be validated before it is used for robot planning or collision checking.
