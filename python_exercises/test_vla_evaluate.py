import unittest

try:
    import torch
    from vla_evaluate import evaluate_cartesian
except ImportError:
    torch = None


@unittest.skipIf(torch is None, "PyTorch is an optional dependency")
class FakePolicy(torch.nn.Module if torch is not None else object):
    def forward(self, images, tokens, state):
        batch = images.shape[0]
        return {
            "position_delta_m": torch.zeros(batch, 3),
            "quaternion_xyzw": torch.tensor([[0.0, 0.0, 0.0, 1.0]]).repeat(batch, 1),
            "phase_logits": torch.tensor([[0.0, 2.0]]).repeat(batch, 1),
        }


@unittest.skipIf(torch is None, "PyTorch is an optional dependency")
class TestVLAEvaluation(unittest.TestCase):
    def test_cartesian_and_phase_metrics(self):
        batch = {
            "image": torch.zeros(2, 3, 8, 8),
            "tokens": torch.ones(2, 3, dtype=torch.long),
            "state": torch.zeros(2, 5),
            "position_delta": torch.zeros(2, 3),
            "quaternion": torch.tensor([[0.0, 0.0, 0.0, 1.0]]).repeat(2, 1),
            "phase": torch.tensor([1, 1]),
        }
        result = evaluate_cartesian(FakePolicy(), [batch])
        self.assertAlmostEqual(result["position_mae_mm"], 0.0)
        self.assertAlmostEqual(result["orientation_mean_deg"], 0.0)
        self.assertAlmostEqual(result["phase_accuracy"], 1.0)
        self.assertEqual(result["sample_count"], 2)


if __name__ == "__main__":
    unittest.main()
