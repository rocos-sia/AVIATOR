"""Only change the source/stratification of 32 true-goal Critic anchors.

Reproduce the prior terminal-anchor fit and compare it with a pool containing
every goal in the already-used fitting data, teacher pool and first60k replay.
No new environment interaction, Actor update, feature or validation label.
"""
import argparse
from collections import defaultdict
import hashlib
import json
from pathlib import Path
import time

import numpy as np
import torch

from tools.gfr1_remount_evaluate import dump, sha
from tools.gfr3_train_sac_demo import fingerprint
from tools.gfr4_common import KEYS, demonstrations, replay_prefix, require_memory_limit, restore
from tools.gfr5_validate_supervision import value_update
from tools.gfr11_critic_repair import values, terminal_gate


def replay_goal_cases(artifacts, replay):
    indices = np.flatnonzero((replay['terminals'].ravel() == 1) & (replay['rewards'].ravel() > 0))
    wanted = set(indices.tolist()); cases = {}
    for rank in (0, 1):
        start = None
        with (artifacts / 'bc' / f'worker_{rank}.jsonl').open() as stream:
            for line in stream:
                row = json.loads(line)
                if row['event'] == 'reset':
                    start = row['global_steps'] // 2
                    if start >= 30000:
                        break
                if row['event'] == 'episode_end' and row['termination'] == 'end':
                    assert start is not None
                    index = (start + row['steps'] - 1) * 2 + rank
                    if index in wanted:
                        cases[index] = row['case']
    assert set(cases) == wanted, 'Missing provenance for a historical successful transition'
    return cases


class GoalPool:
    def __init__(self, data, provenance):
        self.data = data
        self.provenance = provenance
        self.tree = {}
        for i, meta in enumerate(provenance):
            installation, _ = meta['case'].split('/')
            states = self.tree.setdefault(installation, {}).setdefault(meta['case'], {})
            state = data['observations'][i].tobytes()
            states.setdefault(state, []).append(i)
        self.installations = sorted(self.tree)

    def sample(self, rng, count):
        # Equal installation quota when count is divisible by installations;
        # then equal case, state and available-action probabilities.
        n = len(self.installations)
        selected = np.tile(np.arange(n), count // n)
        if count % n:
            selected = np.r_[selected, rng.choice(n, count % n, replace=False)]
        rng.shuffle(selected)
        result = []
        for index in selected:
            cases = self.tree[self.installations[index]]
            case = sorted(cases)[int(rng.integers(len(cases)))]
            states = cases[case]
            state = list(states)[int(rng.integers(len(states)))]
            result.append(int(rng.choice(states[state])))
        return np.asarray(result, np.int64)


def stack_transitions(arrays):
    # Saved demonstrations use scalar rewards; OnlineReplay uses length-one
    # vectors. Normalize both schemas without changing their numeric values.
    return {k: np.stack([np.asarray(row, np.float32).reshape(-1) for row in rows])
            for k, rows in arrays.items()}


def build_goal_pool(a, fit, groups):
    arrays = {k: [] for k in KEYS}; provenance = []; seen = {}
    def add(data, index, case, origin):
        reward = float(np.asarray(data['rewards'][index]).item())
        terminal = float(np.asarray(data['terminals'][index]).item())
        assert terminal == 1 and reward > 0
        obs = np.asarray(data['observations'][index], np.float32)
        action = np.asarray(data['actions'][index], np.float32)
        key = (case, obs.tobytes(), action.tobytes())
        if key in seen:
            old = seen[key]
            for field in KEYS:
                np.testing.assert_allclose(np.asarray(arrays[field][old]).ravel(),
                    np.asarray(data[field][index]).ravel(), atol=1e-6, rtol=0)
            provenance[old]['origins'].append(origin)
            return
        seen[key] = len(provenance)
        for field in KEYS:
            arrays[field].append(np.asarray(data[field][index], np.float32).copy())
        provenance.append(dict(case=case, origins=[origin]))
    by_group = {g['id']: g for g in groups}
    idx = np.flatnonzero((fit['terminals'] == 1) & (fit['feasible'] == 1))
    for i in idx:
        add(fit, i, by_group[int(fit['group'][i])]['case'], f'fit:{int(i)}')
    for file in sorted((a.artifacts / 'demonstrations').glob('*.npz')):
        with np.load(file) as data:
            for i in np.flatnonzero((data['terminals'].ravel() == 1) & (data['rewards'].ravel() > 0)):
                add(data, i, file.stem.replace('__', '/'), f'teacher:{file.name}:{int(i)}')
    with np.load(a.artifacts / 'bc/online_replay.npz') as saved:
        replay = {k: saved[k][:60000].copy() for k in KEYS}
    cases = replay_goal_cases(a.artifacts, replay)
    for index, case in sorted(cases.items()):
        add(replay, index, case, f'prefix_replay:{index}')
    packed = stack_transitions(arrays)
    pool = GoalPool(packed, provenance)
    counts = dict(unique_transitions=len(provenance), installations=len(pool.tree),
        cases=sum(len(cases) for cases in pool.tree.values()),
        states=sum(len(states) for cases in pool.tree.values() for states in cases.values()),
        source_counts={origin: sum(any(s.startswith(origin + ':') for s in p['origins']) for p in provenance)
                       for origin in ('fit', 'teacher', 'prefix_replay')})
    np.savez_compressed(a.output / 'all_training_goals.npz', **packed)
    dump(a.output / 'goal_provenance.json', dict(**counts, records=provenance,
        stratification='Equal installation quota, then uniform case, distinct observation/state, and action. Exact duplicate state/actions merged.'))
    return pool, counts


def six_goals(a):
    diagnostic = json.loads((a.previous / 'terminal_sampling_diagnosis.json').read_text())
    fields = {k: [] for k in ('observations', 'actions', 'rewards', 'terminals', 'feasible')}
    rows = diagnostic['old_teacher_goal_retention']
    for meta in rows:
        with np.load(a.artifacts / 'demonstrations' / (meta['case'].replace('/', '__') + '.npz')) as data:
            for k in fields:
                fields[k].append(1. if k == 'feasible' else data[k][meta['frame']])
    return {k: np.asarray(v, np.float32) for k, v in fields.items()}, rows


def goal_predictions(learner, data, metadata):
    with torch.no_grad():
        obs = torch.as_tensor(data['observations'], device=learner.device)
        act = torch.as_tensor(data['actions'], device=learner.device)
        qs = [q(obs, act).ravel().cpu().numpy() for q in (learner.q1, learner.q2)]
    result = []
    for i, meta in enumerate(metadata):
        truth = float(data['rewards'][i])
        result.append(dict(case=meta['case'], truth=truth, q1=float(qs[0][i]), q2=float(qs[1][i]),
            min_q=float(min(qs[0][i], qs[1][i])),
            max_critic_absolute_error=max(abs(float(qs[0][i])-truth), abs(float(qs[1][i])-truth))))
    return result


def verify_control(learner, a, digest):
    old_result = json.loads((a.previous / 'terminal_anchors/result.json').read_text())
    assert digest == old_result['bellman_batch_digest'], 'Original Bellman batch stream changed'
    old = torch.load(a.previous / 'terminal_anchors/critic_final.pt', map_location=learner.device, weights_only=True)
    differences = {}
    for name in ('actor', 'q1', 'q2', 'target1', 'target2'):
        differences[name] = max(float((v-old[name][k]).abs().max()) for k, v in getattr(learner, name).state_dict().items())
    if max(differences.values()) > 1e-6:
        raise AssertionError(('Control does not reproduce previous fit', differences))
    return differences


def run(a):
    require_memory_limit()
    a.output.mkdir(parents=True, exist_ok=False)
    input_files = sorted((a.previous / 'data').glob('*'))
    input_files += sorted((a.artifacts / 'demonstrations').glob('*.npz'))
    input_files += [a.artifacts / 'bc' / name for name in ('sac_060000.pt', 'online_replay.npz', 'worker_0.jsonl', 'worker_1.jsonl')]
    input_files += [a.previous / 'terminal_anchors/critic_final.pt', a.previous / 'terminal_anchors/result.json',
                    a.previous / 'terminal_sampling_diagnosis.json', a.source / 'shared_bc/actor_round_2.pt']
    sources = [Path(__file__), Path(__file__).with_name('gfr11_critic_repair.py'),
               Path(__file__).with_name('gfr5_validate_supervision.py'), Path(__file__).with_name('gfr3_sac.py'),
               Path(__file__).with_name('gfr4_common.py'), Path(__file__).with_name('gfr2_train_shared_bc.py')]
    frozen = {str(p.resolve()): sha(p) for p in input_files + sources}
    with np.load(a.previous / 'data/fit.npz') as archive:
        fit = {k: archive[k].copy() for k in archive.files}
    groups = json.loads((a.previous / 'data/fit_groups.json').read_text())
    pool, counts = build_goal_pool(a, fit, groups)
    retained, metadata = six_goals(a)
    datasets = dict(fit=fit, six_old_teacher_goals=retained,
        all_training_goals={**pool.data, 'rewards': pool.data['rewards'].ravel(),
            'terminals': pool.data['terminals'].ravel(), 'feasible': np.ones(len(pool.provenance), np.float32)})
    for name in ('fresh_test', 'fresh_development', 'trajectory_validation', 'installation_test', 'historical_nine'):
        with np.load(a.previous / f'data/{name}.npz') as archive:
            datasets[name] = {k: archive[k].copy() for k in archive.files}
    fit_observations = {row.tobytes() for row in fit['observations']}
    fit_observations.update(row.tobytes() for row in pool.data['observations'])
    for name in ('fresh_test', 'fresh_development'):
        assert not fit_observations.intersection(row.tobytes() for row in datasets[name]['observations'])
    # The six probes are now deliberate fitting anchors, not generalization evidence.
    for obs, act in zip(retained['observations'], retained['actions']):
        assert np.any(np.all(pool.data['observations'] == obs, axis=1) & np.all(pool.data['actions'] == act, axis=1))
    dump(a.output / 'protocol.json', dict(seed=11, updates_per_arm=10000, actor_frozen=True,
        observation_dim=128, continuous_action_dim=2, actor_updates=0,
        arms=['reproduced_previous_anchors', 'all_training_goal_strata'],
        only_intervention='Source and sampling distribution of the32 successful terminal anchors',
        ordinary_batch='Unchanged128 teacher+96 first60k replay+32 paired transitions, identical streams',
        failure_anchor='Unchanged32 failure anchors, exact same sampled IDs',
        losses='Original MSE Bellman loss plus mean failure MSE plus mean success MSE; coefficients1 unchanged',
        start='Same original60k networks, targets, optimizers and RNG',
        success_pool=counts, normalization_unchanged=True, actor_training_allowed=False,
        checkpoint_selection='Fixed final only; no validation-driven checkpoint or tuning',
        retention_gate='Every one of the six old goals within0.25 for BOTH critics',
        generalization_gate='Same frozen fresh trajectory/development terminal gate as previous experiment',
        scope='Single-seed supervision ablation. Old teacher probes are training retention, not heldout.',
        inputs_and_sources=frozen))
    failures = np.flatnonzero(fit['feasible'] == 0)
    successes = np.flatnonzero((fit['terminals'] == 1) & (fit['feasible'] == 1))
    results = {}; ordinary_hashes = []; failure_hashes = []; rng_hashes = []
    for mode in ('reproduced_previous_anchors', 'all_training_goal_strata'):
        out = a.output / mode; out.mkdir()
        learner, identity = restore(a.artifacts, a.source, 'bc')
        learner.actor.requires_grad_(False); learner.log_alpha.requires_grad_(False)
        alpha = learner.log_alpha.detach().clone()
        demo = demonstrations(a.artifacts, learner.device)
        replay = replay_prefix(a.artifacts, 'bc', learner.device)
        tensors = tuple(torch.as_tensor(fit[k], device=learner.device).reshape(len(fit[k]), -1) for k in KEYS)
        goal_tensors = tuple(torch.as_tensor(pool.data[k], device=learner.device) for k in KEYS)
        main_rng = np.random.default_rng(11); anchor_rng = np.random.default_rng(12)
        goal_rng = np.random.default_rng(13)
        sparse_digest = hashlib.sha256(); full_digest = hashlib.sha256()
        fail_digest = hashlib.sha256(); rng_digest = hashlib.sha256()
        goal_counts = np.zeros(len(pool.provenance), np.int64)
        initial = values(learner, datasets)
        started = time.perf_counter()
        with (out / 'learning.jsonl').open('x', buffering=1) as log:
            for update in range(1, 10001):
                db = demo.sample(128); ob = replay.sample(96)
                selected = main_rng.integers(len(groups), size=32)
                ids = np.array([main_rng.integers(groups[i]['start'], groups[i]['end']) for i in selected])
                pb = tuple(t[ids] for t in tensors)
                batch = tuple(torch.cat(parts) for parts in zip(db, ob, pb))
                for tensor in batch:
                    raw = tensor.detach().cpu().numpy().tobytes()
                    full_digest.update(raw)
                    if update % 100 == 0:
                        sparse_digest.update(raw)
                fail_ids = anchor_rng.choice(failures, 32)
                old_success_ids = anchor_rng.choice(successes, 32)  # Preserve previous failure RNG stream.
                fail_digest.update(fail_ids.tobytes())
                failure_batch = tuple(t[fail_ids] for t in tensors)
                if mode == 'reproduced_previous_anchors':
                    success_batch = tuple(t[old_success_ids] for t in tensors)
                else:
                    goal_ids = pool.sample(goal_rng, 32)
                    np.add.at(goal_counts, goal_ids, 1)
                    success_batch = tuple(t[goal_ids] for t in goal_tensors)
                losses = value_update(learner, batch, [failure_batch, success_batch])
                if update % 100 == 0:
                    rng_digest.update(torch.cuda.get_rng_state().cpu().numpy().tobytes())
                if update % 1000 == 0:
                    row = dict(update=update, seconds=time.perf_counter()-started,
                        old_goal_predictions=goal_predictions(learner, retained, metadata), **losses)
                    log.write(json.dumps(row)+'\n')
                    dump(a.output / 'status.json', dict(phase='frozen_critic_update', mode=mode,
                        update=update, budget=10000, actor_updates=0, gpu=torch.cuda.get_device_name()))
                    print(json.dumps(dict(event='update', mode=mode, **row)), flush=True)
        assert fingerprint(learner.actor) == identity['actor'] and torch.equal(learner.log_alpha, alpha)
        assert learner.updates == 60000
        if mode == 'reproduced_previous_anchors':
            reproduced = verify_control(learner, a, sparse_digest.hexdigest())
        learner.save(out / 'critic_final.pt', 60000)
        final = values(learner, datasets)
        six = goal_predictions(learner, retained, metadata)
        retention = all(row['max_critic_absolute_error'] <= .25 for row in six)
        generalization = terminal_gate(final)
        result = dict(initial=initial, final=final, six_old_goals=six,
            six_goal_retention_passed=retention, fresh_terminal_gate=generalization,
            actor_unchanged=True, alpha_unchanged=True, actor_updates=0,
            bellman_batch_digest=sparse_digest.hexdigest(), full_bellman_batch_digest=full_digest.hexdigest(),
            failure_anchor_ids_digest=fail_digest.hexdigest(), torch_rng_digest=rng_digest.hexdigest(),
            original_network_identity=identity, reproduction_max_absolute_differences=reproduced if mode.startswith('reproduced') else None)
        if mode == 'all_training_goal_strata':
            dump(out / 'success_sampling_counts.json', [dict(**p, sampled=int(c)) for p, c in zip(pool.provenance, goal_counts)])
            assert np.all(goal_counts > 0), 'Some known successes never sampled'
        dump(out / 'result.json', result); results[mode] = result
        ordinary_hashes.append(full_digest.hexdigest()); failure_hashes.append(fail_digest.hexdigest()); rng_hashes.append(rng_digest.hexdigest())
        del learner, demo, replay, tensors, goal_tensors
        torch.cuda.empty_cache()
    assert len(set(ordinary_hashes)) == len(set(failure_hashes)) == len(set(rng_hashes)) == 1
    assert all(sha(p) == h for p, h in frozen.items()), 'Frozen source/input mutation'
    dump(a.output / 'results.json', results)
    improved = results['all_training_goal_strata']
    status = dict(phase='completed' if improved['fresh_terminal_gate']['passed'] and improved['six_goal_retention_passed']
                        else 'stopped_validation_not_qualified', execution_completed=True,
        six_goal_retention_passed=improved['six_goal_retention_passed'],
        fresh_terminal_gate_passed=improved['fresh_terminal_gate']['passed'], actor_training_started=False,
        actor_updates=0, same_all_ordinary_batches=True, same_all_failure_anchor_ids=True,
        same_torch_rng_stream=True, previous_fit_reproduced=True, frozen_inputs_unchanged=True)
    dump(a.output / 'status.json', status)
    write_report(a, results, status)
    print(json.dumps(status), flush=True)


def write_report(a, results, status):
    old, new = [results[k] for k in ('reproduced_previous_anchors', 'all_training_goal_strata')]
    lines = ['# 补齐成功终止监督：最小配对对照', '',
        '原60k Actor、网络结构、普通训练数据、失败监督、损失权重和每组10k更新预算不变。',
        '唯一变化是每批32条成功监督的来源与分层分布。旧对照先复现上轮权重，普通批次、失败采样及Torch随机流核对一致。', '',
        '|旧教师成功终点|真实奖励|原成功池 Q|补齐分层 Q|补齐后两个Critic最大误差|',
        '|---|---:|---:|---:|---:|']
    for x, y in zip(old['six_old_goals'], new['six_old_goals']):
        lines.append(f'|{x["case"]}|{x["truth"]:.4f}|{x["min_q"]:.4f}|{y["min_q"]:.4f}|{y["max_critic_absolute_error"]:.4f}|')
    lines += ['', '以上六条已进入监督池，只能证明已知成功保留，不能当作泛化成功。', '',
        '|样本|原成功池失败 MAE|补齐失败 MAE|原成功池完成 MAE|补齐完成 MAE|',
        '|---|---:|---:|---:|---:|']
    for split in ('fit', 'all_training_goals', 'fresh_test', 'fresh_development', 'trajectory_validation', 'installation_test', 'historical_nine'):
        cells = [r['final'][split][kind].get('mae') for kind in ('failure', 'success') for r in (old, new)]
        lines.append('|'+split+'|'+'|'.join('—' if c is None else f'{c:.4f}' for c in cells)+'|')
    lines += ['', '表中为双Q最小值；资格门槛分别检查两个Critic。',
        'fresh_test 的轨迹40/41及fresh_development仍未参与拟合；其他集合含旧训练经验，属于诊断。', '',
        '状态：'+json.dumps(status, ensure_ascii=False), '',
        *['- '+reason for reason in new['fresh_terminal_gate']['failures']], '',
        '本轮不更新Actor，也不宣称完成率或在线时延获得改善。']
    (a.output / 'report.md').write_text('\n'.join(lines)+'\n')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('artifacts', 'source', 'previous', 'output'):
        parser.add_argument('--'+name, type=Path, required=True)
    args = parser.parse_args()
    for name in ('artifacts', 'source', 'previous', 'output'):
        setattr(args, name, getattr(args, name).resolve())
    try:
        run(args)
    except BaseException as error:
        if args.output.exists():
            dump(args.output / 'status.json', dict(phase='stopped_error', execution_completed=False,
                actor_training_started=False, error=repr(error)))
        raise
