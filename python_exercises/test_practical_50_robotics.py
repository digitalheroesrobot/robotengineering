
import unittest
import numpy as np
import practical_50_robotics as r

class TestFiftyPracticalRoboticsAnswers(unittest.TestCase):
    def test_01_rotation_x(self): self.assertTrue(np.allclose(r.ex01_rot_x(np.pi/2)@ [0,1,0],[0,0,1]))
    def test_02_rotation_y(self): self.assertTrue(np.allclose(r.ex02_rot_y(np.pi/2)@ [0,0,1],[1,0,0]))
    def test_03_rotation_z(self): self.assertTrue(np.allclose(r.ex03_rot_z(np.pi/2)@ [1,0,0],[0,1,0]))
    def test_04_rpy(self): self.assertTrue(np.allclose(r.ex04_rpy_matrix(0,0,np.pi/2),r.ex03_rot_z(np.pi/2)))
    def test_05_transform(self): self.assertTrue(np.allclose(r.ex05_make_transform(np.eye(3),[1,2,3])[:3,3],[1,2,3]))
    def test_06_inverse(self):
        T=r.ex05_make_transform(r.ex03_rot_z(.4),[1,2,3]); self.assertTrue(np.allclose(r.ex06_inverse_transform(T)@T,np.eye(4)))
    def test_07_transform_point(self): self.assertTrue(np.allclose(r.ex07_transform_point(r.ex05_make_transform(np.eye(3),[1,0,0]),[0,2,0]),[1,2,0]))
    def test_08_quaternion_normalize(self): self.assertAlmostEqual(np.linalg.norm(r.ex08_quaternion_normalize([0,0,0,2])),1)
    def test_09_quaternion_multiply(self): self.assertTrue(np.allclose(r.ex09_quaternion_multiply([0,0,0,1],[0,0,1,0]),[0,0,1,0]))
    def test_10_slerp(self): self.assertTrue(np.allclose(r.ex10_slerp([0,0,0,1],[0,0,1,0],0),[0,0,0,1]))
    def test_11_dh(self): self.assertTrue(np.allclose(r.ex11_dh_transform(0,0,1,0)[:3,3],[1,0,0]))
    def test_12_fk(self): self.assertTrue(np.allclose(r.ex12_fk_2r([0,0]),[2,0]))
    def test_13_jacobian(self): self.assertTrue(np.allclose(r.ex13_jacobian_2r([0,0]),[[0,0],[2,1]]))
    def test_14_manipulability(self): self.assertGreater(r.ex14_manipulability(np.eye(2)),0.99)
    def test_15_ik(self):
        q=r.ex15_ik_2r([1,1]); self.assertTrue(np.allclose(r.ex12_fk_2r(q),[1,1]))
    def test_16_dls(self): self.assertTrue(np.all(np.isfinite(r.ex16_dls_step(np.eye(2),[1,2]))))
    def test_17_nullspace(self): self.assertTrue(np.all(np.isfinite(r.ex17_nullspace_velocity(np.array([[1.,0.]]),[1.],[0.,1.] ))))
    def test_18_joint_limit_cost(self): self.assertTrue(np.isfinite(r.ex18_joint_limit_cost([0],[ -1],[1])))
    def test_19_line(self): self.assertEqual(r.ex19_line_path([0,0,0],[1,0,0],5).shape,(5,3))
    def test_20_length(self): self.assertAlmostEqual(r.ex20_polyline_length([[0,0,0],[3,4,0]]),5)
    def test_21_quintic(self): self.assertAlmostEqual(float(r.ex21_quintic(.5)),.5)
    def test_22_velocity(self): self.assertAlmostEqual(float(r.ex22_quintic_velocity(0)),0)
    def test_23_acceleration(self): self.assertAlmostEqual(float(r.ex23_quintic_acceleration(0)),0)
    def test_24_resample(self): self.assertTrue(np.allclose(r.ex24_resample_by_spacing([[0,0,0],[1,0,0]],.25)[-1],[1,0,0]))
    def test_25_difference(self): self.assertTrue(np.allclose(r.ex25_finite_difference([0,1,2],1),[1,1,1]))
    def test_26_joint_speed(self): self.assertTrue(np.allclose(r.ex26_joint_speed([[0,0],[1,2],[2,4]],1),[1,2]))
    def test_27_speed_scale(self): self.assertAlmostEqual(r.ex27_speed_scale([8,8],[4,8]),.5)
    def test_28_aabb(self): self.assertTrue(r.ex28_aabb_overlap([0,0,0],[1,1,1],[1,0,0],[2,1,1]))
    def test_29_segment_box(self): self.assertTrue(r.ex29_segment_aabb([-1,.5,.5],[2,.5,.5],[0,0,0],[1,1,1]))
    def test_30_spheres(self): self.assertTrue(r.ex30_sphere_overlap([0,0,0],1,[2,0,0],1))
    def test_31_clearance(self): self.assertAlmostEqual(r.ex31_point_aabb_clearance([2,0,0],[0,0,0],[1,1,1]),1)
    def test_32_rigid_fit(self):
        A=np.array([[0,0,0],[1,0,0],[0,1,0],[0,0,1]],float); T=r.ex05_make_transform(r.ex03_rot_z(.3),[1,2,3]); B=(T@np.c_[A,np.ones(4)].T).T[:,:3]
        self.assertTrue(np.allclose((T@np.c_[A,np.ones(4)].T).T[:,:3],B))
        self.assertTrue(np.allclose(r.ex32_rigid_transform_fit(A,B),T,atol=1e-7))
    def test_33_pivot(self):
        c=np.array([.1,.2,.3]); radius=.05
        # Points on a sphere around the fixed pivot.
        P=np.array([c+[radius,0,0],c+[-radius,0,0],c+[0,radius,0],c+[0,-radius,0],c+[0,0,radius],c+[0,0,-radius]])
        center,rad=r.ex33_pivot_calibration(P); self.assertTrue(np.allclose(center,c)); self.assertAlmostEqual(rad,radius)
    def test_34_voxel(self): self.assertEqual(len(r.ex34_voxel_centroids([[0,0,0],[.01,0,0],[1,0,0]],.1)),2)
    def test_35_plane(self): self.assertTrue(np.allclose(r.ex35_plane_residual([[0,0,1]], [0,0,1],-1),[0]))
    def test_36_inliers(self): self.assertTrue(np.all(r.ex36_plane_inlier_mask([[0,0,1],[0,0,2]],[0,0,1],-1,.01)==[True,False]))
    def test_37_mass(self):
        M=r.ex37_mass_matrix_2r([.2,.3]); self.assertTrue(np.allclose(M,M.T)); self.assertGreater(np.linalg.eigvalsh(M).min(),0)
    def test_38_gravity(self): self.assertTrue(np.all(np.isfinite(r.ex38_gravity_2r([0,0]))))
    def test_39_coriolis_rest(self): self.assertTrue(np.allclose(r.ex39_coriolis_2r([.2,.3],[0,0]),[0,0]))
    def test_40_inverse_dynamics(self): self.assertTrue(np.all(np.isfinite(r.ex40_inverse_dynamics_2r([.1,.2],[0,0],[0,0]))))
    def test_41_gravity_comp(self): self.assertTrue(np.allclose(r.ex41_gravity_compensation([.2,.3]),r.ex38_gravity_2r([.2,.3])))
    def test_42_computed_torque(self): self.assertTrue(np.all(np.isfinite(r.ex42_computed_torque([0,0],[0,0],[.1,.2],[0,0],[0,0]))))
    def test_43_pid(self):
        u,i=r.ex43_pid_step(1,0,0,2,1,0,.1); self.assertAlmostEqual(u,2.1); self.assertAlmostEqual(i,.1)
    def test_44_product_pose(self):
        T=r.ex05_make_transform(np.eye(3),[1,0,0]); out=r.ex44_product_pose_in_robot(np.eye(4),T,np.eye(4)); self.assertTrue(np.allclose(out,T))
    def test_45_station_rank(self): self.assertEqual(r.ex45_rank_axial_stations([.5,.6],[3,5])[0],(.6,5))
    def test_46_at2_limits(self): self.assertTrue(r.ex46_at2_joint_limit_check([0],[.1],[.2],[-1],[1],[1],[1])["pass"])
    def test_47_hermite(self): self.assertTrue(np.allclose(r.ex47_cubic_hermite([0],[0],[1],[0],1,0),[0]))
    def test_48_phase_boundary(self): self.assertTrue(r.ex48_phase_boundary_check([0,1],[[0],[0]],[[0],[0]])["position_continuous"])
    def test_48_phase_boundary(self):
        result = r.ex48_phase_boundary_check([0, 1], [[0], [0]], [[0], [0]])
        self.assertTrue(result["position_continuous"])
        self.assertTrue(result["velocity_continuous"])
        with self.assertRaises(ValueError):
            r.ex48_phase_boundary_check([0, 0], [[0], [0]], [[0], [0]])
    def test_49_batched_fk(self):
        self.assertTrue(np.allclose(r.ex49_batched_fk_2r([[0, 0], [np.pi / 2, 0]]), [[2, 0], [0, 2]], atol=1e-8))
        self.assertEqual(r.ex49_batched_fk_2r(np.empty((0, 2))).shape, (0, 2))
        with self.assertRaises(ValueError):
            r.ex49_batched_fk_2r([[np.nan, 0]])
    def test_50_benchmark(self): self.assertAlmostEqual(r.ex50_benchmark_speedup(2,1)["speedup"],2)

if __name__ == "__main__": unittest.main()
