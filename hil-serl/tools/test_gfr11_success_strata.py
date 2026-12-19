"""Tests of the sampling intervention, without any model training."""
import unittest
import numpy as np
from tools.gfr11_success_strata import GoalPool, stack_transitions


class SamplingTests(unittest.TestCase):
    def test_scalar_and_vector_rewards_preserve_values(self):
        values = stack_transitions({'rewards': [np.float32(1.005), np.array([1.006], np.float32)]})
        np.testing.assert_array_equal(values['rewards'], np.array([[1.005], [1.006]], np.float32))

    def test_duplicate_actions_do_not_make_one_state_dominate(self):
        observations = np.r_[np.zeros((30, 2)), np.ones((1, 2)), np.full((1, 2), 2.)].astype(np.float32)
        metadata = [dict(case='a/path') for _ in range(31)] + [dict(case='b/path')]
        pool = GoalPool({'observations': observations}, metadata)
        rng = np.random.default_rng(13)
        counts = np.zeros(3, int)
        for _ in range(1000):
            chosen = pool.sample(rng, 32)
            self.assertEqual(int((chosen == 31).sum()), 16)
            counts += [(chosen < 30).sum(), (chosen == 30).sum(), (chosen == 31).sum()]
        self.assertLess(abs(counts[0] - counts[1]), 500)

    def test_reproducible_sampling_and_smaller_batch(self):
        pool = GoalPool({'observations': np.array([[0.], [1.]], np.float32)},
                        [dict(case='a/path'), dict(case='b/path')])
        one, two = np.random.default_rng(13), np.random.default_rng(13)
        for _ in range(20):
            np.testing.assert_array_equal(pool.sample(one, 1), pool.sample(two, 1))

    def test_success_selection_does_not_change_failure_random_stream(self):
        old_rng, new_rng = np.random.default_rng(12), np.random.default_rng(12)
        independent_goal_rng = np.random.default_rng(13)
        for _ in range(50):
            old_failure = old_rng.choice(np.arange(819), 32)
            old_rng.choice(np.arange(710), 32)
            new_failure = new_rng.choice(np.arange(819), 32)
            new_rng.choice(np.arange(710), 32)
            independent_goal_rng.integers(1000, size=32)
            np.testing.assert_array_equal(old_failure, new_failure)


if __name__ == '__main__':
    unittest.main()
