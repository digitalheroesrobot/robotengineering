"""Unit tests for Course 2 Open3D exercises."""

import unittest

import numpy as np
import open3d as o3d

from course_02_open3d import (
    make_cube_corner_cloud,
    make_plane_with_noise,
    make_colored_box,
    transform_cloud,
)


class Open3DCourseTests(unittest.TestCase):
    def test_cube_cloud_has_eight_corners_and_expected_bounds(self):
        cloud = make_cube_corner_cloud(0.2)
        self.assertEqual(len(cloud.points), 8)
        np.testing.assert_allclose(cloud.get_min_bound(), [0, 0, 0])
        np.testing.assert_allclose(cloud.get_max_bound(), [0.2, 0.2, 0.2])

    def test_cube_rejects_nonpositive_side(self):
        with self.assertRaises(ValueError):
            make_cube_corner_cloud(0)

    def test_plane_cloud_is_nonempty_and_near_z_zero(self):
        cloud = make_plane_with_noise(noise_sigma=0)
        points = np.asarray(cloud.points)
        self.assertEqual(len(points), 400)
        self.assertAlmostEqual(float(np.max(np.abs(points[:, 2]))), 0.0)

    def test_plane_rejects_invalid_dimensions(self):
        with self.assertRaises(ValueError):
            make_plane_with_noise(rows=1)

    def test_transform_translates_points_without_mutating_input(self):
        cloud = make_cube_corner_cloud()
        transform = np.eye(4)
        transform[:3, 3] = [1.0, 2.0, 3.0]
        moved = transform_cloud(cloud, transform)
        np.testing.assert_allclose(moved.get_min_bound(), [1, 2, 3])
        np.testing.assert_allclose(cloud.get_min_bound(), [0, 0, 0])

    def test_transform_rejects_wrong_shape(self):
        with self.assertRaises(ValueError):
            transform_cloud(make_cube_corner_cloud(), np.eye(3))

    def test_transform_rejects_nonrigid_rotation(self):
        transform = np.eye(4)
        transform[0, 0] = 2.0
        with self.assertRaises(ValueError):
            transform_cloud(make_cube_corner_cloud(), transform)

    def test_mesh_has_triangles_and_expected_dimensions(self):
        mesh = make_colored_box()
        self.assertGreater(len(mesh.triangles), 0)
        np.testing.assert_allclose(
            mesh.get_max_bound() - mesh.get_min_bound(), [0.1, 0.1, 0.1]
        )


if __name__ == "__main__":
    unittest.main()
