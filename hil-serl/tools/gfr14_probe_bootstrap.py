"""Read-only two-step probes: exact next-terminal Q and resulting TD target error.

First actions come from audited passing examples at mixed states. The next
action is sampled from the original frozen Actor. For a terminal next step,
the target network's Q(s',a') can be compared with an exact return, including
the same SAC entropy term. No critic or policy updates and no corrections.
"""
import argparse
import gc
import json
from pathlib import Path
import numpy as np
import torch
from tools.gfr1_remount_evaluate import dump, sha
from tools.gfr1_train_direct_only import install_guards
from tools.gfr2_teacher import make_env
from tools.audit_static_collision import CollisionChecker
from tools.gfr3_demo_transitions import unpack_state, pack_state
from tools.gfr3_sac import GAMMA
from tools.gfr4_common import require_memory_limit
from tools.gfr11_critic_repair import single_step
from tools.gfr14_collision_features import LocalGeometry
from tools.gfr14_diagnose_critic import load_models


def run(a):
    require_memory_limit(); install_guards()
    out = a.root / 'bootstrap_probe'; out.mkdir(exist_ok=False)
    models = load_models(a.root); actor = models['local_geometry'].actor
    records = sum([json.loads((a.source / f'dataset/{s}.json').read_text())['records']
                   for s in ('train', 'development')], [])
    records += json.loads((a.coverage / 'new_records.json').read_text())
    records = {r['case']: r for r in records}
    datasets = {}; selections = []
    for split, groupfile in (('fit', 'fit_groups.json'), ('fresh_development', 'development_groups.json')):
        with np.load(a.repair / f'data/{split}.npz') as d:
            datasets[split] = {k: d[k].copy() for k in d.files}
        d = datasets[split]
        groups = json.loads((a.repair / 'data' / groupfile).read_text())
        eligible = []
        for g in groups:
            idx = np.flatnonzero(d['group'] == g['id'])
            good = (d['feasible'][idx] == 1) & (d['terminals'][idx] == 0)
            if good.any() and (d['feasible'][idx] == 0).any():
                eligible.append(g)
        take = min(24 if split == 'fit' else 8, len(eligible))
        for i in np.linspace(0, len(eligible)-1, take, dtype=int):
            selections.append(dict(eligible[i], split=split))
    dump(out / 'protocol.json', dict(frozen_actor=True, actor_updates=0, selected_states=len(selections),
        selection='Uniform in sorted eligible group list: up to24 fitting and8 development mixed states',
        first_actions='Two passing nonterminal actions: nearest and farthest from deterministic Actor action',
        subsequent_actions='Three fixed-seed stochastic Actor draws per branch',
        exact_target_scope='Only branches whose second step truly terminates; nonterminal branches excluded from calibration',
        selection_bias='Boundary-enriched diagnostic, not failure prevalence or full-task success',
        inputs={str(a.root / mode / 'critic_final.pt'): sha(a.root / mode / 'critic_final.pt') for mode in models}))
    rows = []; group_number = 0
    for case in sorted({g['case'] for g in selections}):
        record = records[case]
        env = make_env(record); audit = CollisionChecker(record['true_model']); geometry = LocalGeometry(record['model'])
        try:
            for g in (g for g in selections if g['case'] == case):
                d = datasets[g['split']]
                if g['split'] == 'fresh_development':
                    path = a.repair / 'baseline' / (case.replace('/', '__') + '.npz')
                else:
                    path = a.artifacts / 'demonstrations' / (case.replace('/', '__') + '.npz')
                    if not path.exists():
                        path = a.coverage / 'teacher' / (case.replace('/', '__') + '.npz')
                with np.load(path) as archive:
                    state = archive['states'][g['frame']].copy()
                idx = np.flatnonzero((d['group'] == g['id']) & (d['feasible'] == 1) & (d['terminals'] == 0))
                observation = unpack_state(env, state)
                np.testing.assert_allclose(observation, d['observations'][idx[0]], atol=1e-5, rtol=0)
                with torch.no_grad():
                    mean, _ = actor.sample(torch.tensor(observation, device=models['local_geometry'].device).unsqueeze(0), True)
                distance = np.linalg.norm(d['actions'][idx] - mean[0].cpu().numpy(), axis=1)
                chosen = list(dict.fromkeys([int(idx[np.argmin(distance)]), int(idx[np.argmax(distance)])]))
                for branch, first in enumerate(chosen):
                    unpack_state(env, state)
                    nxt, first_reward, done, _, passed = single_step(env, audit, d['actions'][first])
                    assert passed and not done
                    after = pack_state(env)
                    c, _ = geometry.extract(nxt)
                    augmented = torch.tensor(np.r_[nxt, c], device=models['local_geometry'].device).unsqueeze(0)
                    for seed in range(3):
                        unpack_state(env, after)
                        torch.manual_seed(100000 + group_number*100 + branch*10 + seed)
                        with torch.no_grad():
                            action, logprob = actor.sample(augmented[:, :128])
                            estimates = {}
                            for mode, model in models.items():
                                estimates[mode] = dict(
                                    target_q=float(torch.minimum(model.target1(augmented, action), model.target2(augmented, action)).item()),
                                    online_q=float(torch.minimum(model.q1(augmented, action), model.q2(augmented, action)).item()))
                        _, second_reward, terminal, info, accepted = single_step(env, audit, action[0].cpu().numpy())
                        row = dict(case=case, split=g['split'], group=g['id'], frame=g['frame'], branch=branch,
                            seed=seed, first_reward=first_reward, second_reward=second_reward,
                            second_accepted=accepted, second_terminal=terminal, termination=info['termination'],
                            logprob=float(logprob.item()), predictions=estimates)
                        if terminal:
                            for mode, model in models.items():
                                entry = estimates[mode]
                                entry['exact_future_q'] = second_reward
                                entry['future_q_error'] = entry['target_q']-second_reward
                                entry['sampled_td_target'] = first_reward+GAMMA*(entry['target_q']-model.alpha*float(logprob.item()))
                                entry['exact_two_step_soft_target'] = first_reward+GAMMA*(second_reward-model.alpha*float(logprob.item()))
                        rows.append(row)
                group_number += 1
        finally:
            env.close(); del env, audit, geometry; gc.collect()
        dump(out / 'rows.json', rows)
        dump(out / 'status.json', dict(phase='probing', states_finished=group_number, states_planned=len(selections), sampled_branches=len(rows)))
        print(json.dumps(dict(case=case, states_finished=group_number, branches=len(rows))), flush=True)
    summaries = {}
    for split in ('fit', 'fresh_development'):
        subset = [r for r in rows if r['split'] == split]
        terminals = [r for r in subset if r['second_terminal']]
        failures = [r for r in terminals if not r['second_accepted']]
        summaries[split] = dict(branches=len(subset), terminal_branches=len(terminals), terminal_failures=len(failures), models={})
        for mode in models:
            errors = np.array([r['predictions'][mode]['future_q_error'] for r in failures])
            summaries[split]['models'][mode] = dict(count=len(errors),
                target_q_mae=float(np.abs(errors).mean()) if len(errors) else None,
                optimistic_over_two_fraction=float((errors>2).mean()) if len(errors) else None,
                mean_td_target_error=float((GAMMA*errors).mean()) if len(errors) else None)
    dump(out / 'summary.json', summaries)
    dump(out / 'status.json', dict(phase='completed', execution_completed=True, actor_updates=0,
        critic_updates=0, accepted_audit_violations=0, corrective_calls=0))
    print(json.dumps(summaries), flush=True)


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    for name in ('root', 'repair', 'coverage', 'artifacts', 'source'):
        p.add_argument('--'+name, type=Path, required=True)
    a = p.parse_args()
    for name in ('root', 'repair', 'coverage', 'artifacts', 'source'):
        setattr(a, name, getattr(a, name).resolve())
    run(a)
