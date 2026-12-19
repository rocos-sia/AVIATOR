"""Replay frozen policies on recorded reference states and on their own prefixes."""
import argparse
import json
from pathlib import Path

import numpy as np
import torch

from tools.audit_static_collision import CollisionChecker
from tools.gfr1_remount_evaluate import dump, sha
from tools.gfr1_train_direct_only import install_guards
from tools.gfr2_teacher import make_env
from tools.gfr2_train_shared_bc import cuda_device, load_actor
from tools.gfr3_demo_transitions import pack_state, unpack_state
from tools.gfr4_common import require_memory_limit
from tools.gfr11_critic_repair import single_step


def read(path):
    return json.loads(path.read_text())


def trial(env, audit, actor, device, observation):
    before = env._q.copy()
    with torch.inference_mode():
        action = actor(torch.as_tensor(observation, device=device)).cpu().numpy()
    after_obs, _, done, _, accepted = single_step(env, audit, action)
    candidate = env._last_direct_candidate
    row = dict(action=action, before=before, proposed=candidate['q_next'].copy(),
               accepted=accepted, clearance_m=candidate['d_actual_m'],
               speed_rad_s=candidate['qdot_max_rad_s'])
    assert done != accepted  # The first 20 steps of this case never include the task end.
    return row, after_obs


def replay(args):
    require_memory_limit()
    install_guards()
    device = cuda_device()
    stem = 'development_00__traj_0000'
    records = read(args.paired / 'records.json')
    record = next(r for r in records if r['case'] == stem.replace('__', '/'))
    previous = read(args.paired / f'{stem}.json')['policies']
    checkpoint = {'original_60k': args.original}
    for name in previous:
        if name != 'original_60k':
            checkpoint[name] = args.paired / f'{name}.pt'
    digests = {k:sha(v) for k,v in checkpoint.items()}
    assert digests['original_60k'] == read(args.paired / 'training_complete.json')['checkpoint']
    for name in checkpoint.keys() - {'original_60k'}:
        assert digests[name] == read(args.paired / f'{name}.json')['checkpoint_sha256']
    actors = {k:load_actor(v,device) for k,v in checkpoint.items()}
    env = make_env(record)
    audit = CollisionChecker(record['true_model'])
    traces = {}
    try:
        with np.load(args.reference) as data:
            states = data['states'][:21]
            observations = data['observations'][:20]
            actions = data['actions'][:20]
        bounds = dict(lower=env.lookup.joint_lower.ravel(), upper=env.lookup.joint_upper.ravel())
        for name, actor in actors.items():
            reference = []
            for i in range(20):
                obs = unpack_state(env, states[i])
                np.testing.assert_allclose(obs, observations[i], atol=1e-6, rtol=0)
                row, _ = trial(env, audit, actor, device, obs)
                if name == 'original_60k':
                    np.testing.assert_allclose(row['action'], actions[i], atol=1e-6, rtol=0)
                    np.testing.assert_allclose(pack_state(env), states[i+1], atol=1e-8, rtol=0)
                reference.append(row)
            obs, _ = env.reset(seed=11, options={'trajectory_index':0})
            closed = []
            rescue = None
            for i in range(20):
                state = pack_state(env)
                row, obs = trial(env, audit, actor, device, obs)
                closed.append(row)
                if not row['accepted']:
                    assert previous[name]['full']['first_rejection'] == i+1
                    rescue, _ = trial(env, audit, actors['original_60k'], device, unpack_state(env,state))
                    break
            assert len(closed) == min(20, previous[name]['full']['first_rejection'])
            traces[name] = dict(reference=reference, closed=closed, original_at_rejection=rescue)
        dump(args.output, dict(case=record['case'], checkpoint_sha256=digests,
             reference_sha256=sha(args.reference), dt=env.dt, bounds=bounds,
             joint_order=[f'{side}{i}' for side in ('L','R') for i in range(1,8)], policies=traces))
    finally:
        env.close()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for option in ('paired','original','reference','output'):
        parser.add_argument('--'+option, required=True, type=Path)
    replay(parser.parse_args())
