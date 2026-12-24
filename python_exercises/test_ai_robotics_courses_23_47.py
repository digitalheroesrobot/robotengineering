import unittest, numpy as np
import ai_robotics_courses_23_47 as r

class TestCourses23To47(unittest.TestCase):
 def test23(self): self.assertEqual(r.ex23_standardize([[1,2],[3,2]],[[2,2]])[0].tolist(),[[0,0]])
 def test24(self): np.testing.assert_allclose(r.ex24_linear_regression([[0],[1],[2]],[1,3,5]),[2,1])
 def test25(self): self.assertAlmostEqual(float(r.ex25_softmax([[1,2]]).sum()),1)
 def test26(self): self.assertAlmostEqual(r.ex26_q_update([[0,0],[1,2]],0,1,1,1,.5,.9)[0,1],1.4)
 def test27(self): self.assertEqual(r.ex27_nearest_demo([[0],[1]],[[2],[3]],[.9]).tolist(),[3])
 def test28(self): self.assertAlmostEqual(r.ex28_rgb_to_gray([[[255,255,255]]])[0,0],255)
 def test29(self): self.assertAlmostEqual(r.ex29_iou([0,0,2,2],[1,1,3,3]),1/7)
 def test30(self): np.testing.assert_allclose(r.ex30_depth_to_points([[1]],(1,1,0,0)),[[0,0,1]])
 def test31(self):
  a=np.array([[0,0,0],[1,0,0],[0,1,0],[0,0,1.]])
  th=.3; R=np.array([[np.cos(th),-np.sin(th),0],[np.sin(th),np.cos(th),0],[0,0,1]])
  rr,t=r.ex31_rigid_transform(a,a@R.T+[1,2,3]); np.testing.assert_allclose(rr,R,atol=1e-12); np.testing.assert_allclose(t,[1,2,3],atol=1e-12)
 def test32(self): self.assertAlmostEqual(np.linalg.norm(r.ex32_visual_servo_step([3,4],1,.5)),.5)
 def test33(self): self.assertEqual(r.ex33_validate_task('{"verb":"pick","target":"red"}',["pick"])["target"],"red")
 def test34(self): np.testing.assert_allclose(r.ex34_cosine_similarity([1,0],[[1,0],[0,1]]),[1,0])
 def test35(self): np.testing.assert_array_equal(r.ex35_validate_actions([[0,1]],[-1,0],[1,2]),[[0,1]])
 def test36(self): self.assertLess(r.ex36_topological_order({"sense":["plan"],"plan":["move"]}).index("sense"),2)
 def test37(self): self.assertEqual(r.ex37_sync_nearest(1.01,[.9,1,1.2],.02)[0],1)
 def test38(self): self.assertEqual(r.ex38_astar([[0,0],[1,0]],(0,0),(1,1))[-1],(1,1))
 def test39(self): self.assertGreater(r.ex39_kalman_1d([1,1,1],.01,.1)[-1][0],0)
 def test40(self): self.assertGreater(r.ex40_potential_step([0,0],[1,0],[])[0],0)
 def test41(self): self.assertEqual(set(r.ex41_greedy_assignment([[1,9],[8,2]])),{(0,0),(1,1)})
 def test42(self): self.assertTrue(r.ex42_model_residual([1,2],[1,3],.5)[1])
 def test43(self): self.assertAlmostEqual(r.ex43_validate_ros_sample(10,9.5,"base_link",1),.5)
 def test44(self): self.assertEqual(r.ex44_batches(range(5),2),[[0,1],[2,3],[4]])
 def test45(self): np.testing.assert_array_equal(r.ex45_quantize([-2,0,2],.1),[-20,0,20])
 def test46(self): self.assertEqual(r.ex46_randomize(np.random.default_rng(1),[0],[1],4).shape,(4,1))
 def test47(self): self.assertEqual(r.ex47_safety_gate([0],[-1],[1],True,0,1),(False,"emergency_stop"))

if __name__=="__main__": unittest.main()
