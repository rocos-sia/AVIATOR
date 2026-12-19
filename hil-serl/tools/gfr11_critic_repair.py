"""Return to the original continuous SAC: frozen-Actor Critic supervision test.

No ranker, new observations, action discretization, Actor update or correction.
The two fitting arms receive identical data and Bellman minibatches. The sole
intervention is additional actual terminal-return supervision. Passing this
stage is necessary, not sufficient, for enabling Actor updates.
"""
import argparse
import gc
import hashlib
import json
import multiprocessing as mp
import os
from pathlib import Path
import shutil
import subprocess
import time

import numpy as np
import torch

from tools.audit_static_collision import CollisionChecker
from tools.gfr1_remount_evaluate import audit_motion, dump, sha
from tools.gfr1_train_direct_only import install_guards
from tools.gfr2_teacher import make_env
from tools.gfr2_train_shared_bc import cuda_device, load_actor
from tools.gfr3_demo_transitions import pack_state, unpack_state
from tools.gfr3_train_sac_demo import fingerprint
from tools.gfr4_common import KEYS, demonstrations, replay_prefix, require_memory_limit, restore
from tools.gfr5_pair_data import action_grid
from tools.gfr5_validate_supervision import terminal_stats, value_update


def single_step(env, audit, action):
    """Count actual candidate invocations and audit every accepted transition."""
    x, q, u = env._x.copy(), env._q.copy(), env._u
    instance_override = '_candidate' in env.__dict__
    candidate = env._candidate
    calls = []
    def checked(*args, **kwargs):
        if kwargs.get('structured', False):
            raise AssertionError('Structured action correction requested')
        calls.append(1)
        return candidate(*args, **kwargs)
    env._candidate = checked
    try:
        obs, reward, done, truncated, info = env.step(action)
    finally:
        if instance_override:
            env._candidate = candidate
        else:
            del env._candidate
    if len(calls) != 1 or truncated:
        raise AssertionError(('Invalid single-check transition', len(calls), truncated))
    if any(info[k] for k in ('projection_calls', 'governor_calls', 'recovery_calls')):
        raise AssertionError('Corrective executor called')
    passed = bool(env._last_direct_accepted)
    if passed:
        verdict = audit_motion(env, audit, x, q)
        if verdict['violations']:
            raise AssertionError(('Independent acceptance audit', verdict['violations']))
    else:
        assert done and env._u == u
        np.testing.assert_array_equal(env._q, q)
        np.testing.assert_array_equal(env._x, x)
    return obs, reward / 100., done, info, passed


def baseline_case(record, checkpoint, output):
    install_guards()
    device = cuda_device()
    actor = load_actor(checkpoint, device)
    env = make_env(record)
    audit = CollisionChecker(record['true_model'])
    name = record['case'].replace('/', '__')
    states, observations, actions, timings, rows = [], [], [], [], []
    started = time.perf_counter()
    try:
        termination = 'initialization_invalid'
        if record['valid']:
            budget = int(np.ceil((len(env._traj['x']) - 1) * env.traj_dt / env.dt)) + 1
            with (Path(output) / f'{name}.jsonl').open('x', buffering=1) as log:
                for step in range(budget):
                    states.append(pack_state(env))
                    obs = env.last_policy_observation.copy()
                    observations.append(obs)
                    tick = time.perf_counter()
                    with torch.no_grad():
                        action = actor(torch.as_tensor(obs, device=device)).cpu().numpy()
                    _, reward, done, info, passed = single_step(env, audit, action)
                    ms = 1000 * (time.perf_counter() - tick)
                    actions.append(action); timings.append(ms)
                    termination = info['termination']
                    row = dict(step=step, action=action.tolist(), accepted=passed,
                        progress=info['progress'], reward=reward, termination=termination,
                        elapsed_ms=ms, candidate=env._json_safe_candidate(env._last_direct_candidate))
                    rows.append(row); log.write(json.dumps(row) + '\n')
                    if done:
                        break
                else:
                    termination = 'step_budget'
        np.savez_compressed(Path(output) / f'{name}.npz',
            states=np.asarray(states), observations=np.asarray(observations, np.float32),
            actions=np.asarray(actions, np.float32))
        result = dict(case=record['case'], completed=termination == 'end',
            termination=termination, steps=len(rows),
            first_rejection_step=next((r['step'] + 1 for r in rows if not r['accepted']), None),
            progress=float(env._u / (len(env._traj['x']) - 1)),
            p95_ms=float(np.percentile(timings, 95)) if timings else None,
            p99_ms=float(np.percentile(timings, 99)) if timings else None,
            total_cycle_s=sum(timings) / 1000., wall_s=time.perf_counter() - started,
            accepted_audit_violations=0, actual_candidate_checks=len(rows), corrective_calls=0,
            timing_scope='includes independent audit; parallel diagnostic, not exclusive latency evidence')
        dump(Path(output) / f'{name}.summary.json', result)
        return result
    finally:
        env.close()
        del env, audit
        gc.collect()


def baseline_job(arguments):
    return baseline_case(*arguments)


def baseline(a, records):
    out = a.output / 'baseline'; out.mkdir()
    checkpoint = a.artifacts / 'bc/actor_060000.pt'
    rows = []
    if a.baseline_from is not None:
        previous = json.loads((a.baseline_from / 'protocol.json').read_text())
        assert previous['inputs'][str(checkpoint)] == sha(checkpoint)
        hashes = {}
        for row in json.loads((a.baseline_from / 'baseline/episodes.json').read_text()):
            name = row['case'].replace('/', '__')
            for suffix in ('.jsonl', '.npz', '.summary.json'):
                file = a.baseline_from / 'baseline' / (name + suffix)
                hashes[str(file)] = sha(file)
                shutil.copy2(file, out / file.name)
            with np.load(out / (name + '.npz')) as data:
                assert len(data['states']) == row['steps']
            rows.append(row)
        dump(out / 'import.json', dict(source=str(a.baseline_from), cases=len(rows),
            hashes=hashes, reason='Restart after isolated10GiB cgroup OOM; copied only completed cases. Reproduction gate checks every case again.'))
    completed = {r['case'] for r in rows}
    with mp.get_context('spawn').Pool(processes=a.workers, maxtasksperchild=1) as pool:
        jobs = [(r, str(checkpoint), str(out)) for r in records if r['case'] not in completed]
        for row in pool.imap_unordered(baseline_job, jobs, chunksize=1):
            rows.append(row)
            dump(out / 'episodes.json', sorted(rows, key=lambda r: r['case']))
            dump(a.output / 'status.json', dict(phase='original_60k_baseline',
                completed_evaluations=len(rows), planned_evaluations=len(records), latest=rows[-1]))
            print(json.dumps(dict(event='baseline', **rows[-1])), flush=True)
    historical = json.loads((a.artifacts / 'bc/evaluation_060000/episodes.json').read_text())
    old = {r['case']: r for r in historical}
    mismatches = []
    for r in rows:
        p = old[r['case']]
        if r['completed'] != p['completed'] or r['steps'] != p['steps'] or abs(r['progress'] - p['progress']) > 1e-8:
            mismatches.append(dict(case=r['case'], old=p, new=r))
    result = dict(passed=not mismatches, mismatches=mismatches, splits={})
    for split in ('train', 'development'):
        selected = [r for r in rows if r['case'].startswith(split + '_')]
        result['splits'][split] = dict(cases=len(selected), completed=sum(r['completed'] for r in selected))
    dump(out / 'reproduction_gate.json', result)
    if mismatches:
        raise RuntimeError('Original 60k reproduction changed; stop before fitting')


def prepare(a, records, learner):
    """Reconstruct successors for broad training states; new dev labels stay out."""
    directory = a.output / 'data'; directory.mkdir()
    all_records = {r['case']: r for r in records}
    all_records.update({r['case']: r for r in json.loads((a.coverage / 'new_records.json').read_text())})
    groups = json.loads((a.coverage / 'data/groups.json').read_text())
    selections = [g for g in groups if g['split'] == 'broad_fit']
    arrays = {k: [] for k in (*KEYS, 'feasible', 'group')}; result_groups = []
    for case in sorted({g['case'] for g in selections}):
        file = a.artifacts / 'demonstrations' / (case.replace('/', '__') + '.npz')
        if not file.exists():
            file = a.coverage / 'teacher' / (case.replace('/', '__') + '.npz')
        with np.load(file) as d:
            states = d['states'].copy(); obs = d['observations'].copy(); teacher = d['actions'].copy()
        env = make_env(all_records[case]); audit = CollisionChecker(all_records[case]['true_model'])
        try:
            for g in (g for g in selections if g['case'] == case):
                frame = g['frame']; predicted = learner.predict(obs[frame], deterministic=True)
                extra = [teacher[frame], predicted]
                extra += [np.clip(predicted + delta, -1, 1) for delta in
                          ([.1, 0], [-.1, 0], [0, .1], [0, -.1])]
                gid = len(result_groups); start = len(arrays['actions'])
                for action in action_grid(extra):
                    restored = unpack_state(env, states[frame])
                    np.testing.assert_allclose(restored, obs[frame], atol=1e-5, rtol=0)
                    nxt, reward, done, _, passed = single_step(env, audit, action)
                    for key, value in zip(arrays, (restored, action, reward, nxt, float(done), float(passed), gid)):
                        arrays[key].append(np.array(value, copy=True))
                result_groups.append(dict(id=gid, case=case, frame=frame, split='fit',
                    start=start, end=len(arrays['actions'])))
        finally:
            env.close()
            del env, audit
            gc.collect()
        dump(a.output / 'status.json', dict(phase='reconstructing_broad_transitions', case=case,
            states=len(result_groups), transitions=len(arrays['actions'])))
        print(json.dumps(dict(event='paired_data', case=case, states=len(result_groups))), flush=True)
    packed = {k: np.asarray(v, np.int64 if k == 'group' else np.float32) for k, v in arrays.items()}
    np.savez_compressed(directory / 'fit.npz', **packed)
    dump(directory / 'fit_groups.json', result_groups)
    validation = {}
    with np.load(a.coverage / 'data/transitions.npz') as d:
        for split in ('fresh_test', 'trajectory_validation', 'installation_test'):
            ids = [g['id'] for g in groups if g['split'] == split]
            mask = np.isin(d['group'], ids)
            validation[split] = {k: d[k][mask].copy() for k in
                ('observations', 'actions', 'rewards', 'terminals', 'feasible', 'group')}
    oldgroups = json.loads((a.boundary / 'groups.json').read_text())
    with np.load(a.boundary / 'transitions.npz') as d:
        ids = [g['id'] for g in oldgroups if g['split'] == 'historical_test']
        mask = np.isin(d['group'], ids)
        validation['historical_nine'] = {k: d[k][mask].copy() for k in
            ('observations', 'actions', 'rewards', 'terminals', 'feasible', 'group')}
    fresh = {k: [] for k in ('observations', 'actions', 'rewards', 'terminals', 'feasible', 'group')}
    new_groups = []
    for record in (r for r in records if r['case'].startswith('development_')):
        file = a.output / 'baseline' / (record['case'].replace('/', '__') + '.npz')
        with np.load(file) as d:
            obs = d['observations'].copy(); states = d['states'].copy()
        if not len(obs):
            continue
        env = make_env(record); audit = CollisionChecker(record['true_model'])
        try:
            for frame in sorted({max(0, len(obs) - 21), len(obs) - 1}):
                proposed = learner.predict(obs[frame], deterministic=True)
                extra = [proposed, obs[frame, 33:35]]
                extra += [np.clip(proposed + v, -1, 1) for v in ([.1, 0], [-.1, 0], [0, .1], [0, -.1])]
                gid = len(new_groups); start = len(fresh['actions'])
                for action in action_grid(extra):
                    restored = unpack_state(env, states[frame])
                    np.testing.assert_allclose(restored, obs[frame], atol=1e-5, rtol=0)
                    _, reward, done, _, passed = single_step(env, audit, action)
                    for key, value in zip(fresh, (restored, action, reward, float(done), float(passed), gid)):
                        fresh[key].append(np.array(value, copy=True))
                new_groups.append(dict(id=gid, case=record['case'], frame=frame,
                    start=start, end=len(fresh['actions'])))
        finally:
            env.close()
            del env, audit
            gc.collect()
    validation['fresh_development'] = {k: np.asarray(v, np.int64 if k == 'group' else np.float32)
                                        for k, v in fresh.items()}
    dump(directory / 'development_groups.json', new_groups)
    fit_obs = {row.tobytes() for row in packed['observations']}
    for name, data in validation.items():
        np.savez_compressed(directory / f'{name}.npz', **data)
        if name in ('fresh_test', 'fresh_development'):
            assert not fit_obs.intersection(row.tobytes() for row in data['observations'])
    fail = packed['feasible'] == 0
    assert np.all(packed['terminals'][fail] == 1) and np.all(packed['rewards'][fail] < -9)
    dump(directory / 'gate.json', dict(passed=True, fit_states=len(result_groups),
        fit_transitions=len(packed['actions']), fit_failures=int(fail.sum()),
        fit_goals=int(((packed['terminals'] == 1) & ~fail).sum()),
        fresh_development_states=len(new_groups), accepted_audit_violations=0,
        heldout_paper_data_used=False, ranker_features_used=False,
        validation_caveat='Original 60k saw all eight train installations and traj0/1. Only fresh_test traj40/41 and development are unseen by fitting. Other sets are retention diagnostics.'))
    return packed, validation


def values(learner, datasets):
    result = {}
    with torch.no_grad():
        for name, d in datasets.items():
            obs = torch.as_tensor(d['observations'], device=learner.device)
            act = torch.as_tensor(d['actions'], device=learner.device)
            qs = [net(obs, act).ravel().cpu().numpy() for net in (learner.q1, learner.q2)]
            masks = dict(failure=d['feasible'] == 0, success=(d['terminals'] == 1) & (d['feasible'] == 1))
            result[name] = {label: dict(**terminal_stats(np.minimum(*qs)[mask], d['rewards'][mask]),
                individual_critics=[terminal_stats(q[mask], d['rewards'][mask]) for q in qs])
                for label, mask in masks.items()}
    return result


def terminal_gate(metrics):
    """Diagnostic prerequisites, not a learned safety certificate."""
    failures = []
    for split in ('fresh_test', 'fresh_development'):
        for label, threshold in (('failure', 1.), ('success', .25)):
            row = metrics[split][label]
            required = label == 'failure' or split == 'fresh_test'
            if required and not row['count']:
                failures.append(f'{split}/{label}: missing validation examples')
            if row['count']:
                for i, critic in enumerate(row['individual_critics']):
                    if critic['mae'] > threshold:
                        failures.append(f'{split}/{label}/q{i+1}: MAE {critic["mae"]:.4f} > {threshold}')
                    if label == 'failure' and critic['positive_fraction'] > .01:
                        failures.append(f'{split}/failure/q{i+1}: positive fraction exceeds 1%')
    return dict(passed=not failures, failures=failures)


def fitting(a, data, validation):
    datasets = dict(fit=data, **validation)
    groups = json.loads((a.output / 'data/fit_groups.json').read_text())
    failure = np.flatnonzero(data['feasible'] == 0)
    success = np.flatnonzero((data['terminals'] == 1) & (data['feasible'] == 1))
    assert len(failure) and len(success)
    results = {}; streams = []
    for mode in ('matched_td', 'terminal_anchors'):
        out = a.output / mode; out.mkdir()
        learner, identity = restore(a.artifacts, a.source, 'bc')
        learner.actor.requires_grad_(False); learner.log_alpha.requires_grad_(False)
        alpha = learner.log_alpha.detach().clone()
        demo = demonstrations(a.artifacts, learner.device)
        replay = replay_prefix(a.artifacts, 'bc', learner.device)
        tensors = tuple(torch.as_tensor(data[k], device=learner.device).reshape(len(data[k]), -1) for k in KEYS)
        rng = np.random.default_rng(11); anchor_rng = np.random.default_rng(12)
        initial = values(learner, datasets)
        digest = hashlib.sha256(); history = []; started = time.perf_counter()
        def batch(ids):
            return tuple(t[ids] for t in tensors)
        with (out / 'learning.jsonl').open('x', buffering=1) as log:
            for update in range(1, a.updates + 1):
                db = demo.sample(128); ob = replay.sample(96)
                selected = rng.integers(len(groups), size=32)
                ids = np.array([rng.integers(groups[i]['start'], groups[i]['end']) for i in selected])
                pb = batch(ids)
                merged = tuple(torch.cat(parts) for parts in zip(db, ob, pb))
                # Hash sampled contents periodically; same random stream across arms.
                if update % 100 == 0:
                    for tensor in merged:
                        digest.update(tensor.detach().cpu().numpy().tobytes())
                anchors = [batch(anchor_rng.choice(indices, 32)) for indices in (failure, success)]
                loss = value_update(learner, merged, anchors if mode == 'terminal_anchors' else [])
                if update % 1000 == 0 or update == a.updates:
                    row = dict(update=update, elapsed_s=time.perf_counter()-started,
                        metrics=values(learner, {'fit': data}), **loss)
                    history.append(row); log.write(json.dumps(row) + '\n')
                    dump(a.output / 'status.json', dict(phase='frozen_actor_critic_fitting', mode=mode,
                        update=update, budget=a.updates, actor_updates=0, device=str(learner.device)))
                    print(json.dumps(dict(event='critic_update', mode=mode, **row)), flush=True)
        assert fingerprint(learner.actor) == identity['actor']
        assert torch.equal(learner.log_alpha, alpha)
        assert learner.updates == 60000
        learner.save(out / 'critic_final.pt', 60000)
        learner.export(out / 'unchanged_actor.pt')
        final = values(learner, datasets)
        gate = terminal_gate(final)
        results[mode] = dict(initial=initial, final=final, terminal_gate=gate,
            actor_unchanged=True, alpha_unchanged=True, actor_updates=0,
            bellman_batch_digest=digest.hexdigest(), initial_networks=identity)
        dump(out / 'result.json', results[mode]); streams.append(digest.hexdigest())
        del learner, demo, replay, tensors
        torch.cuda.empty_cache()
    assert streams[0] == streams[1], 'Bellman minibatches differed between arms'
    dump(a.output / 'results.json', results)
    passed = results['terminal_anchors']['terminal_gate']['passed']
    status = dict(phase='terminal_gate_passed_pending_return_validation' if passed else 'stopped_critic_validation_failed',
        execution_completed=True, terminal_gate_passed=passed, actor_training_started=False,
        actor_updates=0, matching_bellman_batches=True,
        failures=results['terminal_anchors']['terminal_gate']['failures'],
        next_step='Frozen-policy return and same-state ordering validation before any Actor update' if passed
                  else 'Do not train Actor: terminal generalization prerequisite failed')
    dump(a.output / 'status.json', status)
    return results, status


def report(a, results, status):
    baseline = json.loads((a.output / 'baseline/reproduction_gate.json').read_text())
    lines = ['# 原始 SAC 的 Critic 修正对照', '',
        '连续动作、128 维原输入、原 60k 网络；Actor/温度冻结。无排序器、无修正。', '',
        f'基线重现：{baseline["splits"]}。', '',
        '| 数据 | 原始 60k 失败 MAE | TD 对照失败 MAE | 修正失败 MAE | 原始完成 MAE | TD 完成 MAE | 修正完成 MAE |',
        '|---|---:|---:|---:|---:|---:|---:|']
    for split in results['matched_td']['final']:
        rows = [results['matched_td']['initial'][split], results['matched_td']['final'][split],
                results['terminal_anchors']['final'][split]]
        cells = [r[label].get('mae') for label in ('failure', 'success') for r in rows]
        lines.append('| ' + split + ' | ' + ' | '.join('—' if v is None else f'{v:.3f}' for v in cells) + ' |')
    lines += ['', '表中为双 Q 最小值；门槛分别检查两个 Critic，不能用一个较好的网络掩盖另一个。', '',
        '门槛：新样本失败 MAE ≤ 1，失败预测为正占比 ≤ 1%；真正完成 MAE ≤ 0.25。均为诊断门槛，不是安全证明。', '',
        'fresh_test 是训练外轨迹 40/41；fresh_development 是本轮基线实际到达的开发状态。其他集合仅作能力保留诊断，不能称为未见安装。', '',
        '末次固定权重验证，没有按验证结果挑选最优步数。端到端时序含独立审计且存在并行，不用于提速结论。', '',
        '最终状态：' + status['phase'], '', *['- ' + reason for reason in status['failures']], '',
        '尚未更新 Actor；终止监督通过后仍需冻结策略的后续回报和同状态动作优劣验证。']
    (a.output / 'report.md').write_text('\n'.join(lines) + '\n')


def main(a):
    require_memory_limit(); install_guards()
    a.output.mkdir(parents=True, exist_ok=False)
    records = sum([json.loads((a.source / f'dataset/{split}.json').read_text())['records']
                   for split in ('train', 'development')], [])
    inputs = [a.artifacts / 'bc/sac_060000.pt', a.artifacts / 'bc/actor_060000.pt',
              a.artifacts / 'bc/online_replay.npz', a.coverage / 'data/transitions.npz',
              a.coverage / 'data/groups.json', a.boundary / 'transitions.npz', a.boundary / 'groups.json',
              a.source / 'dataset/train.json', a.source / 'dataset/development.json']
    inputs += sorted((a.artifacts / 'demonstrations').glob('*.npz'))
    inputs += sorted((a.coverage / 'teacher').glob('*.npz'))
    extra_records = json.loads((a.coverage / 'new_records.json').read_text())
    inputs += [a.coverage / 'new_records.json', a.coverage / 'data/gate.json',
               a.artifacts / 'demonstrations/gate.json']
    inputs += list({Path(r[k]) for r in records + extra_records
                    for k in ('model', 'true_model', 'trajectory_path') if k in r})
    hashes = {str(p): sha(p) for p in inputs}
    sources = {str(p.resolve()): sha(p) for p in Path(__file__).parent.glob('gfr*.py')}
    learner, identity = restore(a.artifacts, a.source, 'bc')
    exported = load_actor(a.artifacts / 'bc/actor_060000.pt', learner.device)
    for name, value in exported.state_dict().items():
        torch.testing.assert_close(value, learner.actor.state_dict()[name], rtol=0, atol=0)
    del exported
    assert json.loads((a.coverage / 'data/gate.json').read_text())['passed']
    assert json.loads((a.artifacts / 'demonstrations/gate.json').read_text())['passed']
    dump(a.output / 'protocol.json', dict(seed=11, checkpoint_step=60000,
        device=str(learner.device), gpu=torch.cuda.get_device_name(), actor_frozen=True, alpha_frozen=True,
        observation_dim=128, continuous_action_dim=2, ranker_used=False, correction_allowed=False,
        unchanged_rewards=True, updates_per_arm=a.updates, checkpoint_selection='fixed final only',
        baseline_cases=len(records), actor_initial_identity=identity['actor'],
        comparison='Same original60k checkpoint, optimizer, targets, 128 demo+96 prefix replay+32 broad paired Bellman samples. Intervention adds 32 actual failure +32 actual goal MSE anchors, coefficient1 each.',
        original_td_control_caveat='Same new paired dataset in BOTH arms; this is not a reproduction of old uniform-replay training.',
        demo_pool='All original audited teacher transitions, persistent; no development labels in training',
        supervision='Nonterminal accepted actions retain original SAC Bellman target. Only true terminal transitions use exact reward.',
        gates=dict(baseline_reproduction=True, failure_mae_max=1., failure_positive_fraction_max=.01,
                   goal_mae_max=.25, both_critics_separately=True,
                   return_and_ranking_validation_required_before_actor=True),
        scope='Single-seed diagnostic. Fresh full trajectories40/41 and development excluded from fitting; historical sets are not unseen-installation tests.',
        actor_stage_if_qualified='Same60k Actor, fixed .14 demo weight and256-step curriculum/.25 original starts; controlled short continuation only after return validation.',
        inputs=hashes, sources=sources, pid=os.getpid()))
    dump(a.output / 'resource_start.json', dict(nvidia_smi=subprocess.check_output(['nvidia-smi'], text=True)))
    try:
        baseline(a, records)
        data, validation = prepare(a, records, learner)
        del learner; torch.cuda.empty_cache()
        results, status = fitting(a, data, validation)
        assert all(sha(p) == h for p, h in {**hashes, **sources}.items()), 'Frozen input/source changed'
        report(a, results, status)
        dump(a.output / 'integrity.json', dict(passed=True, inputs_unchanged=True, sources_unchanged=True))
        print(json.dumps(status), flush=True)
    except BaseException as error:
        dump(a.output / 'status.json', dict(phase='stopped_error', execution_completed=False,
            actor_training_started=False, error=repr(error)))
        raise


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('artifacts', 'source', 'coverage', 'boundary', 'output'):
        parser.add_argument('--' + name, required=True, type=Path)
    parser.add_argument('--updates', type=int, default=10000)
    parser.add_argument('--workers', type=int, default=2)
    parser.add_argument('--baseline-from', type=Path)
    args = parser.parse_args()
    if args.updates <= 0 or args.workers < 1:
        parser.error('Positive budgets required')
    for name in ('artifacts', 'source', 'coverage', 'boundary', 'output'):
        setattr(args, name, getattr(args, name).resolve())
    if args.baseline_from is not None:
        args.baseline_from = args.baseline_from.resolve()
    main(args)
