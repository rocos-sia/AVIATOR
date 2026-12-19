"""Guard the prerequisites before a frozen-Actor diagnostic can advance."""
import copy
import unittest
import numpy as np

from tools.gfr11_critic_repair import single_step, terminal_gate


def passing_metrics():
    return {split: {label: dict(count=10, individual_critics=[
        dict(mae=mae, positive_fraction=0.), dict(mae=mae, positive_fraction=0.)])
        for label, mae in (('failure', .5), ('success', .1))}
        for split in ('fresh_test', 'fresh_development')}


class GateTests(unittest.TestCase):
    def test_instrumentation_does_not_leave_environment_reference_cycle(self):
        class RejectedEnvironment:
            def __init__(self):
                self._x = np.zeros(2); self._q = np.zeros(14); self._u = 0.
                self._last_direct_accepted = False
            def _candidate(self, *args, **kwargs):
                return None
            def step(self, action):
                self._candidate(structured=False)
                return np.zeros(128), -1000., True, False, dict(
                    projection_calls=0, governor_calls=0, recovery_calls=0)
        env = RejectedEnvironment()
        for _ in range(3):
            _, reward, done, _, passed = single_step(env, None, np.zeros(2))
            self.assertTrue(done); self.assertFalse(passed)
            self.assertEqual(reward, -10.)
            self.assertNotIn('_candidate', env.__dict__)

    def test_bad_second_critic_is_not_hidden_by_twin_minimum(self):
        metrics = passing_metrics()
        self.assertTrue(terminal_gate(metrics)['passed'])
        metrics['fresh_test']['failure']['individual_critics'][1]['mae'] = 5.
        self.assertFalse(terminal_gate(metrics)['passed'])

    def test_no_goal_data_is_not_successful_validation(self):
        metrics = passing_metrics()
        metrics['fresh_test']['success'] = dict(count=0, individual_critics=[])
        self.assertFalse(terminal_gate(metrics)['passed'])

    def test_improved_failure_fit_cannot_hide_destroyed_goals(self):
        metrics = passing_metrics()
        metrics['fresh_test']['success']['individual_critics'][0]['mae'] = 3.
        self.assertFalse(terminal_gate(metrics)['passed'])

    def test_development_need_not_reach_goal_to_supply_failure_validation(self):
        metrics = passing_metrics()
        metrics['fresh_development']['success'] = dict(count=0, individual_critics=[])
        self.assertTrue(terminal_gate(metrics)['passed'])

    def test_rare_optimistic_failure_is_reported(self):
        metrics = copy.deepcopy(passing_metrics())
        metrics['fresh_development']['failure']['individual_critics'][0]['positive_fraction'] = .02
        self.assertFalse(terminal_gate(metrics)['passed'])


if __name__ == '__main__':
    unittest.main()
