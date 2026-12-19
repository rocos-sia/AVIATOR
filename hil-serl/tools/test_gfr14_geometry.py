"""Physical derivatives, initial-Q equivalence, and action differentiation."""
import unittest
import copy
from types import SimpleNamespace
import numpy as np
import torch
from tools.gfr3_sac import Critic, GaussianActor
from tools.gfr14_collision_features import box_distance_gradient, GeometricCritic, COEFFICIENTS, action_features
from tools.gfr14_critic_ablation import extend_critics, geometry_value_update
from tools.gfr5_validate_supervision import value_update


class GeometryTests(unittest.TestCase):
    def test_zero_geometry_training_update_preserves_original_optimizer_behavior(self):
        torch.manual_seed(23)
        q1, q2 = [Critic(np.zeros(128), np.ones(128)) for _ in range(2)]
        old = SimpleNamespace(actor=GaussianActor(np.zeros(128), np.ones(128)),
            q1=q1, q2=q2, target1=copy.deepcopy(q1).requires_grad_(False),
            target2=copy.deepcopy(q2).requires_grad_(False),
            log_alpha=torch.tensor(-6.), critic_warmup_updates=0,
            q_opt=torch.optim.Adam(list(q1.parameters())+list(q2.parameters()), lr=3e-4))
        extended = copy.deepcopy(old)
        extend_critics(extended, False)
        obs, nxt = torch.randn(32, 128), torch.randn(32, 128)
        act = torch.rand(32, 2)*2-1
        reward = torch.full((32, 1), .005); reward[0]=-10.; reward[1]=1.
        terminal = torch.zeros(32, 1); terminal[:2]=1.
        batch = (obs, act, reward, nxt, terminal)
        augmented = (torch.cat((obs, torch.randn(32, COEFFICIENTS)), 1), act, reward,
                     torch.cat((nxt, torch.randn(32, COEFFICIENTS)), 1), terminal)
        for _ in range(3):
            state = torch.get_rng_state()
            value_update(old, batch, [tuple(v[:1] for v in batch), tuple(v[1:2] for v in batch)])
            torch.set_rng_state(state)
            geometry_value_update(extended, augmented,
                [tuple(v[:1] for v in augmented), tuple(v[1:2] for v in augmented)])
            for name in ('q1', 'q2', 'target1', 'target2'):
                for key, value in getattr(old, name).state_dict().items():
                    torch.testing.assert_close(value, getattr(extended, name).base.state_dict()[key], rtol=0, atol=0)
                self.assertEqual(torch.count_nonzero(getattr(extended, name).geometry_weight).item(), 0)

    def test_box_gradient_matches_finite_difference_including_interior(self):
        points = np.array([[.3, .4, .5], [0., 0., 0.], [-.8, .1, .01], [.04, -.6, -.2]])
        half = np.array([.1, .2, .3])
        for sign in (-1, 1):
            _, grad = box_distance_gradient(points, half, sign)
            for j in range(3):
                step = np.zeros(3); step[j] = 1e-6
                finite = (box_distance_gradient(points+step, half, sign)[0] -
                          box_distance_gradient(points-step, half, sign)[0])/(2e-6)
                np.testing.assert_allclose(grad[:, j], finite, atol=1e-8, rtol=0)

    def test_zero_extension_preserves_initial_q_and_action_gradient(self):
        torch.manual_seed(11)
        base = Critic(np.zeros(128), np.ones(128))
        augmented = GeometricCritic(base, True)
        obs = torch.randn(16, 128+COEFFICIENTS)
        act = torch.randn(16, 2).requires_grad_()
        reference = base(obs[:, :128], act)
        actual = augmented(obs, act)
        torch.testing.assert_close(reference, actual, rtol=0, atol=0)
        g1, = torch.autograd.grad(reference.sum(), act)
        g2, = torch.autograd.grad(actual.sum(), act)
        torch.testing.assert_close(g1, g2, rtol=0, atol=0)

    def test_action_features_use_direction_not_post_action_checks(self):
        coefficients = torch.zeros(1, COEFFICIENTS)
        coefficients.reshape(1, 8, 5)[..., 0] = 1.
        coefficients.reshape(1, 8, 5)[..., 2] = 2.
        action = torch.tensor([[.2, 0.]], requires_grad=True)
        feature = action_features(coefficients, action).reshape(1, 8, 5)
        torch.testing.assert_close(feature[..., 3], torch.full((1, 8), 1.4))
        gradient, = torch.autograd.grad(feature[..., 3].sum(), action)
        torch.testing.assert_close(gradient, torch.tensor([[16., 0.]]))


if __name__ == '__main__':
    unittest.main()
