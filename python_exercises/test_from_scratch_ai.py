import unittest
import numpy as np
import from_scratch_ai as ai


class TestFromScratchModels(unittest.TestCase):
    def test_linear_regression_learns_line(self):
        x = np.arange(10, dtype=float).reshape(-1, 1)
        y = 3.0 * x[:, 0] - 2.0
        w, b, loss = ai.train_linear_regression(x, y, learning_rate=0.02, epochs=1500)
        self.assertAlmostEqual(w[0], 3.0, places=2)
        self.assertAlmostEqual(b, -2.0, places=1)
        self.assertLess(loss[-1], loss[0])

    def test_logistic_regression_separates_data(self):
        x = np.array([[-2.], [-1.], [1.], [2.]])
        y = np.array([0, 0, 1, 1])
        w, b, _ = ai.train_logistic_regression(x, y, epochs=800)
        self.assertEqual((ai.sigmoid(x @ w + b) >= .5).astype(int).tolist(), y.tolist())

    def test_sigmoid_is_stable(self):
        result = ai.sigmoid([-1000., 0., 1000.])
        self.assertTrue(np.all(np.isfinite(result)))
        np.testing.assert_allclose(result, [0., .5, 1.], atol=1e-12)

    def test_mlp_learns_xor(self):
        x = np.array([[0., 0.], [0., 1.], [1., 0.], [1., 1.]])
        y = np.array([0, 1, 1, 0])
        model = ai.train_two_layer_mlp(x, y, hidden_dim=12, learning_rate=.1, epochs=3000, seed=5)
        pred = np.argmax(ai.predict_two_layer_mlp(model, x), axis=1)
        np.testing.assert_array_equal(pred, y)

    def test_convolution(self):
        image = np.arange(1, 10, dtype=float).reshape(3, 3)
        kernel = np.ones((2, 2))
        np.testing.assert_allclose(ai.conv2d_valid(image, kernel), [[12., 16.], [24., 28.]])

    def test_attention_mask(self):
        q = k = np.eye(2)
        v = np.array([[1., 2.], [3., 4.]])
        out, weights = ai.scaled_dot_product_attention(q, k, v, [[False, True], [False, False]])
        np.testing.assert_allclose(weights[0], [1., 0.])
        np.testing.assert_allclose(out[0], v[0])

    def test_invalid_training_input(self):
        with self.assertRaises(ValueError):
            ai.train_linear_regression([[1.], [2.]], [1.])


if __name__ == "__main__":
    unittest.main()
