import unittest
import numpy as np
from tools.gfr15_failure_supervision import labels, metrics, gate


class FailureSupervisionTests(unittest.TestCase):
    def test_feasible_nonterminal_is_not_terminal_success_or_reward_rewrite(self):
        data = dict(rewards=np.array([-.0001, .005, 1.005, -10.001]),
            terminals=np.array([0, 0, 1, 1]), feasible=np.array([1, 1, 1, 0]))
        before = {k: v.copy() for k, v in data.items()}
        np.testing.assert_array_equal(labels(data), [0, 0, 0, 1])
        for key in data:
            np.testing.assert_array_equal(data[key], before[key])

    def test_rejection_requires_terminal_and_audited_label_agreement(self):
        with self.assertRaises(AssertionError):
            labels(dict(rewards=np.array([-10.]), terminals=np.array([0])))
        with self.assertRaises(AssertionError):
            labels(dict(rewards=np.array([-10.]), terminals=np.array([1]), feasible=np.array([1])))

    def test_separate_missed_failure_from_feasible_false_rejection(self):
        result = metrics([.9, .2, .5, .1], [1, 1, 0, 0])
        self.assertEqual(result['missed_failure'], 1)
        self.assertEqual(result['false_reject'], 1)
        self.assertEqual(result['failure_recall'], .5)
        self.assertEqual(result['feasible_false_reject'], .5)

    def test_no_failure_subset_does_not_claim_perfect_recall(self):
        self.assertIsNone(metrics([.1, .2], [0, 0])['failure_recall'])

    def test_gate_requires_both_fresh_splits_and_old_goals(self):
        good = dict(overall=metrics([.9, .1], [1, 0]))
        result = dict(fresh_test=good, fresh_development=good,
            six_old_goals=dict(overall=metrics(np.zeros(6), np.zeros(6))))
        self.assertTrue(gate(result)['passed'])
        result['fresh_development'] = dict(overall=metrics([.4, .1], [1, 0]))
        self.assertFalse(gate(result)['passed'])


if __name__ == '__main__':
    unittest.main()
