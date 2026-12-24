import unittest
import numpy as np
import robotics_ai_2026 as ai


class TestAttention(unittest.TestCase):
    def test_softmax_stable(self):
        p = ai.softmax([[1000., 1001.]])
        self.assertTrue(np.all(np.isfinite(p)))
        self.assertAlmostEqual(float(p.sum()), 1.)

    def test_attention_shapes_and_rows(self):
        q = np.array([[1., 0.], [0., 1.]])
        k = np.array([[1., 0.], [0., 1.]])
        v = np.array([[2., 0.], [0., 3.]])
        out, weights = ai.scaled_dot_product_attention(q, k, v)
        self.assertEqual(out.shape, (2, 2))
        np.testing.assert_allclose(weights.sum(axis=1), 1.)

    def test_attention_mask(self):
        q = k = np.eye(2)
        v = np.array([[1., 2.], [3., 4.]])
        out, weights = ai.scaled_dot_product_attention(q, k, v, [[False, True], [False, False]])
        np.testing.assert_allclose(weights[0], [1., 0.])
        np.testing.assert_allclose(out[0], v[0])

    def test_attention_rejects_all_masked(self):
        with self.assertRaises(ValueError):
            ai.scaled_dot_product_attention(np.eye(2), np.eye(2), np.eye(2), np.ones((2, 2), bool))


class TestDataAndMetrics(unittest.TestCase):
    def test_episode_split_no_leakage(self):
        ids = np.array(["a", "a", "b", "b", "c", "c", "d", "d"])
        tr, te = ai.split_by_episode(ids, seed=3)
        self.assertFalse(set(ids[tr]) & set(ids[te]))
        self.assertEqual(set(tr) | set(te), set(range(len(ids))))

    def test_metrics(self):
        p = np.array([[.9, .1], [.2, .8], [.7, .3]])
        result = ai.classification_metrics(p, [0, 1, 1])
        self.assertAlmostEqual(result["accuracy"], 2/3)
        self.assertGreaterEqual(result["cross_entropy"], 0.)
        self.assertGreaterEqual(ai.expected_calibration_error(p, [0, 1, 1]), 0.)

    def test_metrics_reject_invalid_probabilities(self):
        with self.assertRaises(ValueError):
            ai.classification_metrics([[.2, .2]], [0])

    def test_ece_perfect_confidence(self):
        self.assertAlmostEqual(ai.expected_calibration_error([[1., 0.], [0., 1.]], [0, 1]), 0.)


class TestEstimationAndGeneration(unittest.TestCase):
    def test_kalman_variance_reduces(self):
        out = ai.kalman_filter_1d([1., 1., 1.], .01, .1)
        self.assertLess(out[-1, 1], out[0, 1])

    def test_kalman_empty(self):
        self.assertEqual(ai.kalman_filter_1d([], .01, .1).shape, (0, 2))

    def test_ddpm_reverse_mean_shape(self):
        x = np.array([.2, -.4])
        result = ai.ddpm_reverse_mean(x, np.zeros(2), .1, .5)
        np.testing.assert_allclose(result, x / np.sqrt(.9))

    def test_ddpm_invalid_schedule(self):
        with self.assertRaises(ValueError):
            ai.ddpm_reverse_mean([0.], [0.], 1., .5)


class TestRobotLearningInterfaces(unittest.TestCase):
    def test_domain_randomization_reproducible(self):
        a = ai.domain_randomize(np.random.default_rng(12), [0., 1.], [1., 2.], 5)
        b = ai.domain_randomize(np.random.default_rng(12), [0., 1.], [1., 2.], 5)
        np.testing.assert_array_equal(a, b)

    def test_vla_schema(self):
        payload = {"task": "inspect", "frame_id": "base", "timestamp": 12.5,
                   "actions": [[0., .1], [.1, .2]], "units": "rad"}
        result = ai.validate_vla_command(payload, ["inspect"])
        self.assertEqual(result["actions"].shape, (2, 2))

    def test_vla_unknown_task_rejected(self):
        payload = {"task": "move_motor", "frame_id": "base", "timestamp": 1.,
                   "actions": [[0.]], "units": "rad"}
        with self.assertRaises(ValueError):
            ai.validate_vla_command(payload, ["inspect"])

    def test_vla_extra_field_rejected(self):
        payload = {"task": "inspect", "frame_id": "base", "timestamp": 1.,
                   "actions": [[0.]], "units": "rad", "shell": "unsafe"}
        with self.assertRaises(ValueError):
            ai.validate_vla_command(payload, ["inspect"])

    def test_action_chunk_limits(self):
        np.testing.assert_allclose(ai.validate_action_chunk([[0., .1], [.2, .2]], [-1., -1.], [1., 1.], .3),
                                   [[0., .1], [.2, .2]])

    def test_action_chunk_rejects_jump(self):
        with self.assertRaises(ValueError):
            ai.validate_action_chunk([[0.], [.8]], [-1.], [1.], .2)

    def test_action_chunk_rejects_position(self):
        with self.assertRaises(ValueError):
            ai.validate_action_chunk([[2.]], [-1.], [1.], .5)

    def test_autonomy_metrics(self):
        result = ai.autonomy_metrics([1, 1, 0], [10, 20, 30], ["timeout", "timeout", "vision"])
        self.assertAlmostEqual(result["success_rate"], 2/3)
        self.assertEqual(result["failure_counts"]["timeout"], 2)


if __name__ == "__main__":
    unittest.main()
