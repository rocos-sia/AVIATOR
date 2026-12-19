"""Stage 1 only: can existing Critic inputs learn audited immediate rejection?

This diagnostic never changes SAC rewards, trains an Actor, chooses an online
action, or queries a simulator. A binary head is NOT a repaired long-horizon Q.
"""
import argparse
import hashlib
import json
from pathlib import Path
import time

import numpy as np
import torch
from torch.nn import functional as F

from tools.gfr1_remount_evaluate import dump, sha
from tools.gfr2_train_shared_bc import cuda_device
from tools.gfr3_sac import Critic
from tools.gfr3_train_sac_demo import fingerprint
from tools.gfr4_common import demonstrations, require_memory_limit
from tools.gfr11_success_strata import GoalPool
from tools.gfr14_collision_features import GeometricCritic
from tools.gfr14_critic_ablation import augment_datasets
from tools.gfr14_prepare_critic_data import load_raw, dependencies


def labels(data):
    """Rejection is a separate target; rewards and terminal flags stay intact."""
    reward = data['rewards'].ravel()
    terminal = data['terminals'].ravel()
    rejected = reward < -9.
    assert np.all(terminal[rejected] == 1)
    assert np.all(reward[~rejected] > -.1), 'Unknown reward/acceptance convention'
    if 'feasible' in data:
        np.testing.assert_array_equal(rejected, data['feasible'].ravel() == 0)
    return rejected.astype(np.float32)


def metrics(probability, rejected, threshold=.5):
    probability = np.asarray(probability).ravel()
    rejected = np.asarray(rejected).ravel().astype(bool)
    assert probability.shape == rejected.shape
    prediction = probability >= threshold
    tp = int(np.sum(prediction & rejected)); fn = int(np.sum(~prediction & rejected))
    fp = int(np.sum(prediction & ~rejected)); tn = int(np.sum(~prediction & ~rejected))
    return dict(count=len(rejected), failures=int(rejected.sum()), feasible=int((~rejected).sum()),
        true_reject=tp, missed_failure=fn, false_reject=fp, true_accept=tn,
        failure_recall=tp/(tp+fn) if tp+fn else None,
        feasible_false_reject=fp/(fp+tn) if fp+tn else None,
        brier=float(np.mean((probability-rejected)**2)))


def gate(results):
    reasons = []
    for split in ('fresh_test', 'fresh_development'):
        row = results[split]['overall']
        if row['failure_recall'] is None or row['failure_recall'] < .99:
            reasons.append(split+': failure recall < 99%')
        if row['feasible_false_reject'] is None or row['feasible_false_reject'] > .01:
            reasons.append(split+': feasible false rejection > 1%')
    if results['six_old_goals']['overall']['false_reject']:
        reasons.append('Some of the six old successful terminal actions are rejected')
    return dict(passed=not reasons, reasons=reasons)


def replay_label_audit(artifacts, data):
    expected = labels(data).astype(bool)
    checked = set(); failures = set()
    for rank in (0, 1):
        with (artifacts / 'bc' / f'worker_{rank}.jsonl').open() as stream:
            for line in stream:
                row = json.loads(line)
                if row['event'] != 'transition':
                    continue
                index = (row['transition']-1)*2+rank
                if index >= len(expected):
                    break
                assert bool(expected[index]) == (not row['accepted'])
                np.testing.assert_allclose(data['observations'][index], row['observation'], atol=1e-6, rtol=0)
                np.testing.assert_allclose(data['actions'][index], row['action'], atol=1e-6, rtol=0)
                assert abs(float(data['rewards'][index].item())-row['reward']) < 1e-5
                checked.add(index)
                if not row['accepted']:
                    failures.add(index)
    assert failures == set(np.flatnonzero(expected).tolist()), 'Not all rejection labels audited'
    return dict(checked_logged_transitions=len(checked), all_rejected_transitions_verified=len(failures),
        accepted_unlogged='Accepted by original strict DirectOnlyEnv reward convention; no new geometric audit')


def new_probe(checkpoint, device, seed):
    # Warm-start the already-tested representation, not the scalar Q output.
    # All three seeds use identical hidden weights; vary head init and samples.
    torch.manual_seed(seed)
    net = GeometricCritic(Critic(np.zeros(128), np.ones(128)).to(device), True)
    net.load_state_dict(checkpoint['q1'])
    torch.nn.init.normal_(net.base.net[-1].weight, std=.01)
    torch.nn.init.zeros_(net.base.net[-1].bias)
    return net


class FailureAnchorPool:
    """Sample equal source quotas, then uniform exact states and their actions."""

    def __init__(self, raw, data, device):
        self.states = {}
        self.rows = {}
        offset = 0
        for source in ('fit', 'replay'):
            rejected = np.flatnonzero(labels(raw[source]))
            self.rows[source] = rejected
            by_state = {}
            for i, obs in enumerate(raw[source]['observations'][rejected], start=offset):
                by_state.setdefault(obs.tobytes(), []).append(i)
            self.states[source] = list(by_state.values())
            offset += len(rejected)
        self.tensors = tuple(torch.cat([data[source][j][ids] for source, ids in self.rows.items()])
                             for j in range(3))
        self.counts = np.zeros(offset, dtype=np.int64)
        assert all(t.device == device for t in self.tensors)

    def sample(self, rng):
        ids = np.array([rng.choice(states[i]) for states in self.states.values()
                        for i in rng.integers(len(states), size=16)])
        rng.shuffle(ids)
        np.add.at(self.counts, ids, 1)
        return ids, tuple(t[ids] for t in self.tensors)

    def coverage(self):
        result = {}
        offset = 0
        for source, rows in self.rows.items():
            counts = self.counts[offset:offset+len(rows)]
            result[source] = dict(eligible_rows=len(rows), states=len(self.states[source]),
                sampled_rows=int(np.count_nonzero(counts)), min_draws=int(counts.min()),
                max_draws=int(counts.max()), total_draws=int(counts.sum()))
            offset += len(rows)
        return result


def main(a):
    require_memory_limit()
    a.output.mkdir(parents=True, exist_ok=False)
    device = cuda_device()
    geometry = json.loads((a.geometry / 'geometry_audit.json').read_text())
    assert geometry['passed']
    paths = dependencies(a) + [a.geometry / 'geometry_cache.npz',
        a.geometry / 'local_geometry/critic_final.pt', Path(__file__)]
    paths += [a.coverage / 'data/groups.json', *(a.artifacts / 'bc' / f'worker_{i}.jsonl' for i in (0, 1))]
    if a.reproduce:
        paths += [a.reproduce / f'seed_{seed}' / name for seed in a.seeds
                  for name in ('results.json', 'probe.pt')]
    if a.match_batches:
        paths.append(a.match_batches / 'results.json')
        paths += [p for seed in a.seeds
                  if (p := a.match_batches / f'seed_{seed}' / 'common_batches.npz').is_file()]
    paths += [Path(__file__).with_name(n) for n in ('gfr14_collision_features.py',
        'gfr14_prepare_critic_data.py', 'gfr14_critic_ablation.py', 'gfr11_success_strata.py', 'gfr3_sac.py')]
    frozen = {str(p.resolve()): sha(p) for p in paths}
    protocol = dict(stage='Immediate rejection supervision only', seeds=a.seeds, updates_per_seed=10000,
        device=str(device), gpu=torch.cuda.get_device_name(), inputs=frozen,
        architecture='Existing geometric Critic q1 trunk, output reset to binary rejection logit; train all probe parameters',
        initialization='Identical frozen local-geometry hidden weights; different output initialization and sampling seeds',
        features='Unchanged obs128, normalized action2 and 40 current-state action-dependent geometry features',
        objective='BCE ordinary batch + BCE32 true failure anchors + BCE32 all-known-goal anchors, each coefficient1',
        ordinary_batch='128 permanent demonstrations + 96 first60k replay + 32 state-balanced paired transitions',
        optimizer='Fresh Adam lr3e-4; gradient norm10; fixed 10k updates; no validation-based model selection',
        evaluation_threshold=.5, failure_recall_minimum=.99, feasible_false_reject_maximum=.01,
        gate='Both fresh splits and all three seeds must pass, six old goal actions must all be accepted',
        scope='Exploratory gate, not a safety guarantee. Correlated actions are not independent trials.',
        split_limit='Fresh splits are previously inspected development diagnostics, not untouched paper test data',
        frozen_actor=True, actor_updates=0, td_updates=0, reward_modified=False, online_ranker=False,
        continuation='Stop if stage1 fails; no automatic Actor or TD training in this script')
    protocol['failure_anchors'] = (
        '16 paired fitting failures and 16 first60k replay failures, uniform distinct states within each source then uniform failed actions'
        if a.failure_pool == 'stratified' else '32 paired fitting failures, uniform rows')
    protocol['reproduce'] = str(a.reproduce) if a.reproduce else None
    protocol['match_batches'] = str(a.match_batches) if a.match_batches else None
    protocol['record_batches'] = a.record_batches
    dump(a.output / 'protocol.json', protocol)
    raw, _ = load_raw(a)
    audit = replay_label_audit(a.artifacts, raw['replay'])
    for name in ('goals', 'teacher', 'six_old_goals'):
        assert not labels(raw[name]).any()
    augmented = augment_datasets(raw, a.geometry / 'geometry_cache.npz')
    data = {name: (torch.as_tensor(d['observations'], device=device),
                   torch.as_tensor(d['actions'], device=device),
                   torch.as_tensor(labels(d)[:, None], device=device)) for name, d in augmented.items()}
    del augmented
    train_names = ('fit', 'teacher', 'replay', 'goals')
    train_states = {o.tobytes() for name in train_names for o in raw[name]['observations']}
    overlap = {name: sum(o.tobytes() in train_states for o in d['observations'])
               for name, d in raw.items() if name not in train_names}
    assert overlap['fresh_test'] == overlap['fresh_development'] == 0
    audit.update(exact_training_state_overlap_rows=overlap,
        training_counts={k: dict(rows=len(raw[k]['actions']), rejected=int(labels(raw[k]).sum()),
            unique_states=len({o.tobytes() for o in raw[k]['observations']})) for k in train_names})
    dump(a.output / 'data_audit.json', audit)
    groups = json.loads((a.repair / 'data/fit_groups.json').read_text())
    group_lookup = {name: {r['id']: r for r in json.loads(path.read_text())} for name, path in (
        ('fit', a.repair / 'data/fit_groups.json'),
        ('fresh_development', a.repair / 'data/development_groups.json'))}
    broad_groups = {r['id']: r for r in json.loads((a.coverage / 'data/groups.json').read_text())}
    for name in ('fresh_test', 'trajectory_validation', 'installation_test'):
        group_lookup[name] = broad_groups
    demo = demonstrations(a.artifacts, device)
    weights = demo.weights.clone(); del demo
    failure_ids = np.flatnonzero(labels(raw['fit']))
    provenance = json.loads((a.success / 'goal_provenance.json').read_text())['records']
    pool = GoalPool(raw['goals'], provenance)
    checkpoint = torch.load(a.geometry / 'local_geometry/critic_final.pt', map_location=device, weights_only=True)
    control = json.loads((a.match_batches / 'results.json').read_text()) if a.match_batches else {}
    all_results = {}
    for seed in protocol['seeds']:
        out = a.output / f'seed_{seed}'; out.mkdir()
        net = new_probe(checkpoint, device, seed)
        initial_digest = fingerprint(net)
        if a.match_batches:
            assert initial_digest == control[str(seed)]['initial_weights_digest']
        optimizer = torch.optim.Adam(net.parameters(), lr=3e-4)
        rng = np.random.default_rng(seed); anchor_rng = np.random.default_rng(seed+1)
        goal_rng = np.random.default_rng(seed+2)
        failure_pool = FailureAnchorPool(raw, data, device) if a.failure_pool == 'stratified' else None
        common_digest = hashlib.sha256()
        common_trace = {name: [] for name in ('teacher', 'replay', 'paired', 'goals')} if a.record_batches else None
        replayed_trace = None
        if a.match_batches:
            trace_path = a.match_batches / f'seed_{seed}' / 'common_batches.npz'
            if trace_path.is_file():
                with np.load(trace_path) as traced:
                    replayed_trace = tuple(traced[name] for name in ('teacher', 'replay', 'paired', 'goals'))
                assert tuple(t.shape for t in replayed_trace) == tuple((10000, n) for n in (128, 96, 32, 32))
        digest = hashlib.sha256(); started = time.perf_counter()
        with (out / 'learning.jsonl').open('x', buffering=1) as stream:
            for step in range(1, 10001):
                if replayed_trace is None:
                    di = torch.multinomial(weights, 128, replacement=True)
                    ri = rng.integers(len(raw['replay']['actions']), size=96)
                    selected = rng.integers(len(groups), size=32)
                    pi = np.array([rng.integers(groups[i]['start'], groups[i]['end']) for i in selected])
                    gi = pool.sample(goal_rng, 32)
                else:
                    di, ri, pi, gi = (t[step-1] for t in replayed_trace)
                if failure_pool is None:
                    fi = anchor_rng.choice(failure_ids, 32)
                    failure_batch = tuple(v[fi] for v in data['fit'])
                else:
                    fi, failure_batch = failure_pool.sample(anchor_rng)
                main_batch = tuple(torch.cat((data['teacher'][j][di], data['replay'][j][ri], data['fit'][j][pi])) for j in range(3))
                batches = (main_batch, failure_batch, tuple(v[gi] for v in data['goals']))
                losses = [F.binary_cross_entropy_with_logits(net(x, action), y) for x, action, y in batches]
                loss = sum(losses)
                if not torch.isfinite(loss):
                    raise FloatingPointError('Nonfinite risk loss')
                optimizer.zero_grad(set_to_none=True); loss.backward()
                torch.nn.utils.clip_grad_norm_(net.parameters(), 10.)
                optimizer.step()
                ordinary_ids = (di.cpu().numpy() if isinstance(di, torch.Tensor) else di, ri, pi)
                for idx in (*ordinary_ids, fi, gi):
                    digest.update(idx.tobytes())
                for idx in (*ordinary_ids, gi):
                    common_digest.update(idx.tobytes())
                if common_trace is not None:
                    for name, idx in zip(common_trace, (*ordinary_ids, gi)):
                        common_trace[name].append(idx)
                if step % 1000 == 0:
                    row = dict(seed=seed, update=step, elapsed_s=time.perf_counter()-started,
                        ordinary_bce=float(losses[0].detach()), failure_bce=float(losses[1].detach()),
                        goal_bce=float(losses[2].detach()))
                    stream.write(json.dumps(row)+'\n'); print(json.dumps(row), flush=True)
                    dump(a.output / 'status.json', dict(phase='stage1_gpu_training', seed=seed, update=step,
                        total_seeds=len(a.seeds), updates_per_seed=10000, actor_updates=0, td_updates=0))
        matched = common_digest.hexdigest()
        if a.match_batches:
            assert matched == control[str(seed)]['ordinary_and_success_batch_digest']
        reproduction_error = None
        if a.reproduce:
            previous = a.reproduce / f'seed_{seed}'
            assert digest.hexdigest() == json.loads((previous / 'results.json').read_text())['batch_digest']
            previous_weights = torch.load(previous / 'probe.pt', map_location=device, weights_only=True)['state_dict']
            reproduction_error = max(float((v-previous_weights[k]).abs().max()) for k, v in net.state_dict().items())
            assert reproduction_error == 0., ('Baseline weights differ', seed, reproduction_error)
        if common_trace is not None:
            np.savez_compressed(out / 'common_batches.npz',
                **{k: np.stack(v) for k, v in common_trace.items()})
        anchor_coverage = failure_pool.coverage() if failure_pool else None
        if anchor_coverage:
            assert all(r['eligible_rows'] == r['sampled_rows'] for r in anchor_coverage.values())
        torch.save(dict(state_dict=net.state_dict(), kind='immediate_rejection_diagnostic', seed=seed), out / 'probe.pt')
        results = {}; probabilities = {}
        net.eval()
        for name, (x, action, y) in data.items():
            with torch.no_grad():
                probability = torch.cat([net(x[i:i+4096], action[i:i+4096]).sigmoid()
                    for i in range(0, len(x), 4096)]).ravel().cpu().numpy()
            rejected = y.ravel().cpu().numpy()
            probabilities[name] = probability
            result = dict(overall=metrics(probability, rejected))
            if 'group' in raw[name]:
                group = raw[name]['group'].ravel()
                result['by_state'] = [dict(group=int(g), case=group_lookup.get(name, {}).get(int(g), {}).get('case'),
                    **metrics(probability[group == g], rejected[group == g])) for g in np.unique(group)]
                cases = sorted({r['case'] for r in result['by_state'] if r['case'] is not None})
                result['by_case'] = {}
                for case in cases:
                    gids = [r['group'] for r in result['by_state'] if r['case'] == case]
                    mask = np.isin(group, gids)
                    result['by_case'][case] = metrics(probability[mask], rejected[mask])
            if name == 'goals':
                result['by_case'] = {}
                for case in sorted({r['case'] for r in provenance}):
                    mask = np.array([r['case'] == case for r in provenance])
                    result['by_case'][case] = metrics(probability[mask], rejected[mask])
            results[name] = result
        result = dict(seed=seed, splits=results, gate=gate(results), batch_digest=digest.hexdigest(),
            ordinary_and_success_batch_digest=matched, initial_weights_digest=initial_digest,
            baseline_weight_max_diff=reproduction_error,
            common_batches_replayed=replayed_trace is not None,
            failure_anchor_coverage=anchor_coverage,
            seconds=time.perf_counter()-started)
        np.savez_compressed(out / 'predictions.npz', **probabilities)
        dump(out / 'results.json', result); all_results[str(seed)] = result
        print(json.dumps(dict(seed=seed, gate=result['gate'])), flush=True)
        del net, optimizer
    assert all(sha(p) == h for p, h in frozen.items())
    passed = all(r['gate']['passed'] for r in all_results.values())
    status = dict(phase='stage1_passed_pending_td_comparison' if passed else 'stopped_stage1_generalization_gate_failed',
        execution_completed=True, stage1_passed=passed, seeds_completed=len(all_results),
        actor_updates=0, td_updates=0, frozen_inputs_unchanged=True)
    dump(a.output / 'results.json', all_results); dump(a.output / 'status.json', status)
    lines = ['# 一步失败监督独立诊断', '',
        '使用现有几何输入、示范、60k回放与配对动作数据。重置二分类输出，训练独立探针；SAC奖励、Actor、长期Q权重全部不变。', '',
        '阈值固定0.5；每个种子的两套新状态都需失败召回≥99%、可行动作误拒≤1%，且六条旧成功全部接受。固定10k更新，未按验证结果挑选权重。', '',
        '|种子|数据|失败召回|可行动作误拒|漏检/失败数|误拒/可行数|', '|---|---|---:|---:|---:|---:|']
    for seed, result in all_results.items():
        for split in ('fit', 'replay', 'fresh_test', 'fresh_development', 'goals', 'six_old_goals'):
            m = result['splits'][split]['overall']
            recall = '—' if m['failure_recall'] is None else f'{100*m["failure_recall"]:.2f}%'
            fp = '—' if m['feasible_false_reject'] is None else f'{100*m["feasible_false_reject"]:.2f}%'
            lines.append(f'|{seed}|{split}|{recall}|{fp}|{m["missed_failure"]}/{m["failures"]}|{m["false_reject"]}/{m["feasible"]}|')
    lines += ['', '这些是反复使用的开发诊断集，不是论文最终盲测。相邻动作相关，样本数量不能作为独立可靠性试验次数。',
        '结果不能解释为新的完整轨迹成功率、Actor改善、长期Q修复或在线加速。', '', json.dumps(status, ensure_ascii=False)]
    (a.output / 'report.md').write_text('\n'.join(lines)+'\n')
    print(json.dumps(status), flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('artifacts', 'source', 'repair', 'success', 'geometry', 'coverage', 'output'):
        parser.add_argument('--'+name, type=Path, required=True)
    parser.add_argument('--failure-pool', choices=('paired', 'stratified'), default='paired')
    parser.add_argument('--reproduce', type=Path, help='Require exact agreement with the saved paired baseline')
    parser.add_argument('--match-batches', type=Path, help='Require the same ordinary and success batches as this run')
    parser.add_argument('--seeds', type=int, nargs='+', default=[11, 23, 47])
    parser.add_argument('--record-batches', action='store_true', help='Persist ordinary and success indices for exact replay')
    args = parser.parse_args()
    for name, value in vars(args).items():
        if isinstance(value, Path):
            setattr(args, name, value.resolve())
    try:
        main(args)
    except BaseException as error:
        if args.output.exists():
            dump(args.output / 'status.json', dict(phase='stage1_error', execution_completed=False,
                error=repr(error), actor_updates=0, td_updates=0))
        raise
