import unittest

try:
    import torch
    from vla_model import FromScratchVLAPolicy, vla_loss
except ImportError:
    torch = None


@unittest.skipIf(torch is None, "PyTorch is an optional dependency")
class TestFromScratchVLAPolicy(unittest.TestCase):
    def test_forward_shapes_and_unit_quaternion(self):
        model = FromScratchVLAPolicy(vocabulary_size=32, robot_state_dim=13,
                                     dim=32, heads=4, layers=1, max_tokens=12)
        output = model(torch.rand(2, 3, 64, 64),
                       torch.tensor([[2, 4, 3, 0], [2, 5, 6, 3]]),
                       torch.rand(2, 13))
        self.assertEqual(tuple(output["position_delta_m"].shape), (2, 3))
        self.assertEqual(tuple(output["quaternion_xyzw"].shape), (2, 4))
        self.assertEqual(tuple(output["phase_logits"].shape), (2, 2))
        norms = torch.linalg.vector_norm(output["quaternion_xyzw"], dim=-1)
        self.assertTrue(torch.allclose(norms, torch.ones_like(norms), atol=1e-5))

    def test_loss_is_finite_and_backpropagates(self):
        model = FromScratchVLAPolicy(16, 8, dim=32, heads=4, layers=1, max_tokens=8)
        output = model(torch.rand(2, 3, 32, 32),
                       torch.tensor([[2, 4, 3], [2, 5, 3]]), torch.rand(2, 8))
        loss, parts = vla_loss(output, torch.zeros(2, 3),
                               torch.tensor([[0., 0., 0., 1.]] * 2),
                               torch.tensor([0, 1]))
        self.assertTrue(torch.isfinite(loss).item())
        loss.backward()
        self.assertIsNotNone(model.position_head.weight.grad)


if __name__ == "__main__":
    unittest.main()
