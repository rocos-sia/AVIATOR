"""Collect audited passing neighbors for the existing stratified failure pool."""
import argparse
import gc
import json
import multiprocessing as mp
from pathlib import Path

import numpy as np

from tools.audit_static_collision import CollisionChecker
from tools.gfr1_remount_evaluate import dump, sha
from tools.gfr1_train_direct_only import install_guards
from tools.gfr2_teacher import make_env
from tools.gfr3_demo_transitions import unpack_state
from tools.gfr4_common import require_memory_limit
from tools.gfr11_critic_repair import single_step
from tools.gfr14_prepare_critic_data import read_npz
from tools.gfr15_failure_supervision import labels

MAX_DISTANCE = .25


def logged_failures(root, replay):
    result = {}
    for rank in (0, 1):
        with (root / 'bc' / f'worker_{rank}.jsonl').open() as stream:
            for line in stream:
                row = json.loads(line)
                if row['event'] != 'transition':
                    continue
                i = (row['transition']-1)*2+rank
                if i >= len(replay['actions']):
                    break
                if not row['accepted']:
                    np.testing.assert_array_equal(replay['observations'][i], np.asarray(row['observation'], dtype=np.float32))
                    np.testing.assert_array_equal(replay['actions'][i], np.asarray(row['action'], dtype=np.float32))
                    result[i] = row
    assert sorted(result) == np.flatnonzero(labels(replay)).tolist()
    return result


def restore_logged(env, row, obs):
    # The exact logged q/x define the physical state. _lift recomputes the basis,
    # using the stored current basis only to determine the signs of its axes.
    return np.r_[row['progress']*(len(env._traj['x'])-1), row['before_x'], row['before_q'],
                 obs[64:92], obs[33:35]*env.r_max, obs[35:39], obs[32]*.1, 1.]


def action_key(action):
    return np.asarray(action, np.float32).tobytes()


def passing_neighbor(env, audit, state, bad, existing):
    options = [a.copy() for a in existing]
    directions = np.array([[np.cos(t), np.sin(t)] for t in np.arange(8)*np.pi/4])
    if len(existing):
        closest = min(existing, key=lambda a: np.linalg.norm(a-bad))
        delta = closest-bad
        if np.linalg.norm(delta) <= MAX_DISTANCE+1e-7:
            return closest, 'reused', 0
        directions = np.vstack((delta/np.linalg.norm(delta), directions))
    options = [np.clip(bad+radius*delta, -1., 1.).astype(np.float32)
               for radius in (.04, .10, .18, MAX_DISTANCE) for delta in directions]
    previous = np.asarray(state[45:47]/env.r_max, np.float32)
    if np.linalg.norm(previous-bad) <= MAX_DISTANCE+1e-7:
        options.append(previous)
    seen = {action_key(bad)}
    checks = 0
    for proposed in sorted(options, key=lambda a: np.linalg.norm(a-bad)):
        key = action_key(proposed)
        if key in seen:
            continue
        seen.add(key)
        unpack_state(env, state)
        checks += 1
        if single_step(env, audit, proposed)[-1]:
            return proposed, 'new_audited', checks
    return None, 'no_passing_neighbor', checks


def collect(job):
    record, items = job
    install_guards()
    env = make_env(record)
    audit = CollisionChecker(record['true_model'])
    results = []
    try:
        for item in items:
            obs, bad = item['obs'], item['action']
            row = item.get('log')
            if row is not None or not len(item['existing']):
                state = restore_logged(env, row, obs) if row is not None else item['state']
                np.testing.assert_allclose(unpack_state(env, state), obs, atol=1e-5, rtol=0)
                _, reward, done, info, accepted = single_step(env, audit, bad)
                assert done and not accepted
                assert abs(reward-item['reward']) <= 1e-6
                if row is not None:
                    for field in ('d_endpoint_m', 'd_swept_m', 'joint_limit_margin_rad', 'qdot_max_rad_s'):
                        assert abs(info[field]-row['trial'][field]) < 1e-8, (field, info[field], row['trial'][field])
            else:
                state = item['state']
                np.testing.assert_allclose(unpack_state(env, state), obs, atol=1e-5, rtol=0)
            good, origin, checks = passing_neighbor(env, audit, state, bad, item['existing'])
            distance = float(np.linalg.norm(good-bad)) if good is not None else None
            assert distance is None or 0. < distance <= MAX_DISTANCE+1e-7
            results.append(dict(index=item['index'], case=record['case'], source=item['source'],
                origin=origin, distance=distance, checks=checks,
                action=good.tolist() if good is not None else None))
        return results
    finally:
        env.close()
        del env, audit
        gc.collect()


def main(a):
    require_memory_limit()
    a.output.mkdir(parents=True, exist_ok=False)
    train = json.loads((a.source/'dataset/train.json').read_text())['records']
    extra = json.loads((a.coverage/'new_records.json').read_text())
    records = {r['case']: r for r in (*train, *extra) if r['case'].startswith('train_')}
    replay = {k: v[:60000] for k,v in read_npz(a.artifacts/'bc/online_replay.npz',
        ('observations', 'actions', 'rewards', 'terminals')).items()}
    replay_rows = logged_failures(a.artifacts, replay)
    fit = read_npz(a.repair/'data/fit.npz')
    groups = json.loads((a.repair/'data/fit_groups.json').read_text())
    group_lookup = {g['id']:g for g in groups}
    jobs = {case: [] for case in records}
    fit_failed = np.flatnonzero(labels(fit))
    expected = len(fit_failed)+len(replay_rows)
    states = {}
    ready = []
    no_actions = np.empty((0,2), np.float32)
    for anchor, idx in enumerate(fit_failed):
        group = group_lookup[int(fit['group'][idx])]
        case = group['case']
        assert case in records
        pos = fit['actions'][group['start']:group['end']][fit['feasible'][group['start']:group['end']]==1]
        obs, bad = fit['observations'][idx], fit['actions'][idx]
        if len(pos):
            good = min(pos, key=lambda a: np.linalg.norm(a-bad))
            distance = float(np.linalg.norm(good-bad))
            if 0.<distance<=MAX_DISTANCE+1e-7:
                ready.append(dict(index=anchor, case=case, source='fit', origin='reused',
                    distance=distance, checks=0, action=good.tolist()))
                continue
        if case not in states:
            name = case.replace('/', '__')+'.npz'
            path = a.artifacts/'demonstrations'/name
            if not path.is_file():
                path = a.coverage/'teacher'/name
            with np.load(path) as d:
                states[case] = d['states']
        jobs[case].append(dict(index=anchor, source='fit', obs=obs, action=bad, existing=pos,
            state=states[case][group['frame']], reward=float(fit['rewards'][idx].item())))
    for anchor, (idx, row) in enumerate(sorted(replay_rows.items()), start=len(fit_failed)):
        jobs[row['case']].append(dict(index=anchor, source='replay', obs=replay['observations'][idx],
            action=replay['actions'][idx], reward=float(replay['rewards'][idx].item()), log=row, existing=no_actions))
    dump(a.output/'protocol.json', dict(training_case_prefix='train_', max_normalized_l2=MAX_DISTANCE,
        radii=[.04,.10,.18,.25], candidate_directions=8, only_direct=True, total=expected,
        reused_existing_before_search=len(ready), fit_sha256=sha(a.repair/'data/fit.npz'),
        replay_sha256=sha(a.artifacts/'bc/online_replay.npz')))
    with mp.get_context('spawn').Pool(a.workers, maxtasksperchild=1) as pool:
        for rows in pool.imap_unordered(collect, ((records[k],v) for k,v in jobs.items() if v), chunksize=1):
            ready.extend(rows)
            dump(a.output/'status.json', dict(phase='collecting', complete=len(ready), total=expected))
            print(json.dumps(dict(case=rows[0]['case'], complete=len(ready), total=expected)), flush=True)
    ready.sort(key=lambda row: row['index'])
    assert [r['index'] for r in ready] == list(range(expected))
    dump(a.output/'pairs.json', ready)
    actions = np.array([r['action'] or [0.,0.] for r in ready], np.float32)
    mask = np.array([r['action'] is not None for r in ready])
    np.savez_compressed(a.output/'pairs.npz', actions=actions, available=mask,
        fit_failure_indices=fit_failed, replay_failure_indices=np.asarray(sorted(replay_rows)))
    dump(a.output/'status.json', dict(phase='ready', complete=len(ready), total=expected,
        paired=int(mask.sum()), replay_reproduced=len(replay_rows), new_audited=sum(r['origin']=='new_audited' for r in ready)))


if __name__ == '__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for name in ('source','artifacts','coverage','repair','output'):
        p.add_argument('--'+name, type=Path, required=True)
    p.add_argument('--workers', type=int, default=3)
    main(p.parse_args())
