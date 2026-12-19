"""Frozen-Actor controlled ablation of local wall geometry in the SAC Critic."""
import argparse
import hashlib
import json
from pathlib import Path
import time
import numpy as np
import torch
from torch.nn import functional as F

from tools.gfr1_remount_evaluate import dump, sha
from tools.gfr3_sac import GAMMA
from tools.gfr3_train_sac_demo import fingerprint
from tools.gfr4_common import KEYS, restore, demonstrations, replay_prefix, require_memory_limit
from tools.gfr11_critic_repair import values, terminal_gate
from tools.gfr11_success_strata import GoalPool, goal_predictions
from tools.gfr14_prepare_critic_data import load_raw, dependencies
from tools.gfr14_collision_features import GeometricCritic, COEFFICIENTS


def extend_critics(learner, enabled):
    for name in ('q1', 'q2', 'target1', 'target2'):
        setattr(learner, name, GeometricCritic(getattr(learner, name), enabled))
    learner.target1.requires_grad_(False); learner.target2.requires_grad_(False)
    learner.original_q_parameters = list(learner.q1.base.parameters()) + list(learner.q2.base.parameters())
    learner.extra_q_parameters = [learner.q1.geometry_weight, learner.q2.geometry_weight]
    # Preserve all existing Adam states, then add zero-initialized weights.
    learner.q_opt.add_param_group(dict(params=learner.extra_q_parameters, lr=3e-4))


def geometry_value_update(learner, batch, anchors):
    obs, act, reward, nxt, terminal = batch
    with torch.no_grad():
        future, logprob = learner.actor.sample(nxt[:, :128])
        target = reward + GAMMA*(1-terminal)*(torch.minimum(
            learner.target1(nxt, future), learner.target2(nxt, future))-learner.log_alpha.exp()*logprob)
    loss = F.mse_loss(learner.q1(obs, act), target) + F.mse_loss(learner.q2(obs, act), target)
    metrics = dict(td_loss=float(loss.detach()))
    for name, anchor in zip(('failure_anchor', 'success_anchor'), anchors):
        x, action, r, _, done = anchor
        assert bool(torch.all(done == 1))
        term = F.mse_loss(learner.q1(x, action), r) + F.mse_loss(learner.q2(x, action), r)
        loss = loss + term; metrics[name] = float(term.detach())
    if not torch.isfinite(loss):
        raise FloatingPointError('Nonfinite critic loss')
    learner.q_opt.zero_grad(set_to_none=True); loss.backward()
    # Existing-parameter clipping is exactly unchanged. Extra weights have
    # their own identical bound in both arms; zero-input control has zero grads.
    torch.nn.utils.clip_grad_norm_(learner.original_q_parameters, 10.)
    torch.nn.utils.clip_grad_norm_(learner.extra_q_parameters, 10.)
    learner.q_opt.step()
    with torch.no_grad():
        for live, target_net in ((learner.q1, learner.target1), (learner.q2, learner.target2)):
            for p, target_p in zip(live.parameters(), target_net.parameters()):
                target_p.lerp_(p, .005)
    learner.critic_warmup_updates += 1
    return metrics


def augment_datasets(raw, cache):
    with np.load(cache) as d:
        lookup = {row.tobytes(): i for i, row in enumerate(d['observations'])}
        features = d['coefficients'].copy()
    result = {}
    for name, dataset in raw.items():
        result[name] = {}
        for key, array in dataset.items():
            if key in ('observations', 'next_observations'):
                indices = np.fromiter((lookup[row.tobytes()] for row in array), dtype=np.int64, count=len(array))
                result[name][key] = np.concatenate((array, features[indices]), axis=1)
            else:
                result[name][key] = array
    return result


def tensors(dataset, device):
    return tuple(torch.as_tensor(dataset[k], device=device).reshape(len(dataset[k]), -1) for k in KEYS)


def verify_old_control(learner, success, batch_hash, fail_hash, rng_hash):
    result = json.loads((success / 'all_training_goal_strata/result.json').read_text())
    assert batch_hash == result['bellman_batch_digest']
    assert fail_hash == result['failure_anchor_ids_digest']
    assert rng_hash == result['torch_rng_digest']
    old = torch.load(success / 'all_training_goal_strata/critic_final.pt', map_location=learner.device, weights_only=True)
    diffs = {}
    for name in ('actor', 'q1', 'q2', 'target1', 'target2'):
        net = learner.actor if name == 'actor' else getattr(learner, name).base
        diffs[name] = max(float((v-old[name][k]).abs().max()) for k, v in net.state_dict().items())
    if max(diffs.values()) > 1e-6:
        raise AssertionError(('Zero-geometry control failed previous-weight reproduction', diffs))
    assert all(torch.count_nonzero(getattr(learner, n).geometry_weight) == 0
               for n in ('q1', 'q2', 'target1', 'target2'))
    return diffs


def main(a):
    require_memory_limit()
    audit = json.loads((a.output / 'geometry_audit.json').read_text())
    assert audit['passed']
    protocol = json.loads((a.output / 'data_protocol.json').read_text())
    assert all(sha(p) == h for p, h in protocol['frozen'].items())
    paths = dependencies(a) + [a.output / 'geometry_cache.npz']
    paths += [Path(__file__).with_name(n) for n in ('gfr14_collision_features.py', 'gfr14_prepare_critic_data.py',
        'gfr14_critic_ablation.py', 'gfr11_success_strata.py', 'gfr11_critic_repair.py', 'gfr3_sac.py', 'gfr4_common.py')]
    frozen = {str(p.resolve()): sha(p) for p in paths}
    raw, metadata = load_raw(a)
    provenance = json.loads((a.success / 'goal_provenance.json').read_text())['records']
    pool = GoalPool(raw['goals'], provenance)
    data = augment_datasets(raw, a.output / 'geometry_cache.npz')
    datasets = {k: v for k, v in data.items() if k not in ('goals', 'teacher', 'replay')}
    datasets['all_training_goals'] = dict(data['goals'], rewards=data['goals']['rewards'].ravel(),
        terminals=data['goals']['terminals'].ravel(), feasible=np.ones(len(provenance), np.float32))
    groups = json.loads((a.repair / 'data/fit_groups.json').read_text())
    failure_ids = np.flatnonzero(raw['fit']['feasible'] == 0)
    old_goal_ids = np.flatnonzero((raw['fit']['terminals'] == 1) & (raw['fit']['feasible'] == 1))
    dump(a.output / 'training_protocol.json', dict(seed=11, updates_per_arm=10000,
        modes=['zero_geometry', 'local_geometry'], actor_frozen=True, alpha_frozen=True,
        actor_observation_dim=128, action_dim=2, new_parameter_count_per_critic=256*COEFFICIENTS,
        geometry='Same40 auxiliary features in both arms; input zeroed only in control',
        initial_q='Exact original60k Q in both arms; zero new weights; original optimizer and normalization restored',
        ordinary_batch='Same128 demonstration+96 prefix replay+32 paired transitions',
        anchors='Same32 failures and32 all-training-goal stratified anchors as preceding ablation',
        objective='Unchanged scalar SAC Q and terminal MSE; no new head, auxiliary loss, ranker or correction',
        actor_cost='Geometry is training Critic only; Actor and evaluation interface unchanged',
        coverage_limit='Point-cloud/wall clearance only; not all self/robot-object contact geometry',
        clipping='Old parameters retain original joint norm10; added parameters separate norm10, same in both arms',
        evaluation='Fixed final weights only. Old six goals within0.25 each, fresh terminal gate unchanged. Return validation required before Actor updates.',
        source_and_inputs=frozen))
    results = {}; hashes = []
    for mode in ('zero_geometry', 'local_geometry'):
        out = a.output / mode; out.mkdir(exist_ok=False)
        learner, identity = restore(a.artifacts, a.source, 'bc')
        learner.actor.requires_grad_(False); learner.log_alpha.requires_grad_(False)
        alpha = learner.log_alpha.detach().clone()
        extend_critics(learner, mode == 'local_geometry')
        fit = tensors(data['fit'], learner.device); goals = tensors(data['goals'], learner.device)
        probe_x, probe_action = fit[0][:128], fit[1][:128]
        with torch.no_grad():
            for name in ('q1', 'q2', 'target1', 'target2'):
                q = getattr(learner, name)
                torch.testing.assert_close(q(probe_x, probe_action), q.base(probe_x[:, :128], probe_action), rtol=0, atol=0)
        demo = demonstrations(a.artifacts, learner.device)
        original_demo = demo.arrays
        demo.arrays = tensors(data['teacher'], learner.device)
        for before, after in zip(original_demo, demo.arrays):
            torch.testing.assert_close(before, after[:, :before.shape[1]], rtol=0, atol=0)
        del original_demo
        replay = replay_prefix(a.artifacts, 'bc', learner.device)
        replay.arrays = [data['replay'][k].reshape(60000, -1) for k in KEYS]
        main_rng = np.random.default_rng(11); anchor_rng = np.random.default_rng(12); goal_rng = np.random.default_rng(13)
        main_hash = hashlib.sha256(); failure_hash = hashlib.sha256(); goal_hash = hashlib.sha256(); rng_hash = hashlib.sha256()
        initial = values(learner, datasets)
        started = time.perf_counter()
        with (out / 'learning.jsonl').open('x', buffering=1) as log:
            for update in range(1, 10001):
                db = demo.sample(128); ob = replay.sample(96)
                selected = main_rng.integers(len(groups), size=32)
                idx = np.array([main_rng.integers(groups[i]['start'], groups[i]['end']) for i in selected])
                pb = tuple(t[idx] for t in fit)
                batch = tuple(torch.cat(parts) for parts in zip(db, ob, pb))
                if update % 100 == 0:
                    for i, tensor in enumerate(batch):
                        main_hash.update((tensor[:, :128] if i in (0, 3) else tensor).detach().cpu().numpy().tobytes())
                fidx = anchor_rng.choice(failure_ids, 32)
                anchor_rng.choice(old_goal_ids, 32)
                gidx = pool.sample(goal_rng, 32)
                failure_hash.update(fidx.tobytes()); goal_hash.update(gidx.tobytes())
                losses = geometry_value_update(learner, batch, [tuple(t[fidx] for t in fit), tuple(t[gidx] for t in goals)])
                if update % 100 == 0:
                    rng_hash.update(torch.cuda.get_rng_state().cpu().numpy().tobytes())
                if update % 1000 == 0:
                    row = dict(update=update, elapsed_s=time.perf_counter()-started,
                        six_old_goals=goal_predictions(learner, data['six_old_goals'], metadata), **losses)
                    log.write(json.dumps(row)+'\n')
                    dump(a.output / 'status.json', dict(phase='frozen_geometry_critic_training', mode=mode,
                        update=update, budget=10000, actor_updates=0, device=str(learner.device)))
                    print(json.dumps(dict(event='critic_update', mode=mode, **row)), flush=True)
        assert fingerprint(learner.actor) == identity['actor'] and torch.equal(alpha, learner.log_alpha)
        assert learner.updates == 60000
        reproduced = None
        if mode == 'zero_geometry':
            reproduced = verify_old_control(learner, a.success, main_hash.hexdigest(), failure_hash.hexdigest(), rng_hash.hexdigest())
        learner.save(out / 'critic_final.pt', 60000)
        final = values(learner, datasets)
        six = goal_predictions(learner, data['six_old_goals'], metadata)
        retention = all(r['max_critic_absolute_error'] <= .25 for r in six)
        gate = terminal_gate(final)
        stream = dict(ordinary=main_hash.hexdigest(), failure=failure_hash.hexdigest(), goals=goal_hash.hexdigest(), torch_rng=rng_hash.hexdigest())
        result = dict(initial=initial, final=final, six_old_goals=six, retention_passed=retention,
            fresh_terminal_gate=gate, actor_unchanged=True, alpha_unchanged=True, actor_updates=0,
            matching_streams=stream, reproduction_max_absolute_difference=reproduced,
            initial_network_identity=identity, device=str(learner.device), gpu=torch.cuda.get_device_name())
        results[mode] = result; hashes.append(stream)
        dump(out / 'result.json', result)
        del learner, fit, goals, demo, replay
        torch.cuda.empty_cache()
    assert hashes[0] == hashes[1]
    assert all(sha(p) == h for p, h in frozen.items())
    dump(a.output / 'results.json', results)
    candidate = results['local_geometry']
    qualified = candidate['retention_passed'] and candidate['fresh_terminal_gate']['passed']
    status = dict(phase='terminal_gate_passed_pending_return_validation' if qualified else 'stopped_critic_gate_failed',
        execution_completed=True, old_goal_retention_passed=candidate['retention_passed'],
        fresh_terminal_gate_passed=candidate['fresh_terminal_gate']['passed'], actor_updates=0,
        actor_training_started=False, matched_streams=True, previous_control_reproduced=True,
        frozen_inputs_unchanged=True, interpretation='Single-seed Critic ablation; no policy completion or latency claim')
    dump(a.output / 'status.json', status)
    report(a, results, status)
    print(json.dumps(status), flush=True)


def report(a, results, status):
    old, new = results['zero_geometry'], results['local_geometry']
    lines = ['# 局部碰撞几何 Critic 配对对照', '',
        '同一原60k Actor与Critic起点、同一数据和补齐成功监督、每组10k更新；Actor冻结。新增参数数目相同，初始Q相同，控制组几何输入置零。', '',
        '|样本|原输入失败MAE|几何输入失败MAE|原输入成功MAE|几何输入成功MAE|',
        '|---|---:|---:|---:|---:|']
    for split in ('fit', 'all_training_goals', 'fresh_test', 'fresh_development', 'trajectory_validation', 'installation_test', 'historical_nine'):
        cells = [r['final'][split][kind].get('mae') for kind in ('failure', 'success') for r in (old, new)]
        lines.append('|'+split+'|'+'|'.join('—' if c is None else f'{c:.4f}' for c in cells)+'|')
    lines += ['', '上表为双Q最小值；通过门槛分别检查两个Critic。', '',
        '|旧成功终点|真实奖励|原输入Q|几何输入Q|几何输入两个Critic最大误差|', '|---|---:|---:|---:|---:|']
    for x, y in zip(old['six_old_goals'], new['six_old_goals']):
        lines.append(f'|{x["case"]}|{x["truth"]:.4f}|{x["min_q"]:.4f}|{y["min_q"]:.4f}|{y["max_critic_absolute_error"]:.4f}|')
    lines += ['', '几何描述只来自当前状态、估计模型及解析局部导数，没有动作后的验收结果；仅覆盖墙面净空，不包含全部自碰撞/机器人与物体接触特征。',
        '旧成功终点属于训练保留检查；fresh_test轨迹40/41和fresh_development不参与训练。',
        'Actor未更新，训练几何开销不计为在线收益。通过终止估值仍需长期回报和策略验证。', '',
        json.dumps(status, ensure_ascii=False), '', *['- '+r for r in new['fresh_terminal_gate']['failures']]]
    (a.output / 'report.md').write_text('\n'.join(lines)+'\n')


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    for name in ('artifacts', 'source', 'repair', 'success', 'output'):
        p.add_argument('--'+name, type=Path, required=True)
    a = p.parse_args()
    for name in ('artifacts', 'source', 'repair', 'success', 'output'):
        setattr(a, name, getattr(a, name).resolve())
    try:
        main(a)
    except BaseException as error:
        if a.output.exists():
            dump(a.output / 'status.json', dict(phase='critic_stopped_error', execution_completed=False,
                actor_updates=0, error=repr(error)))
        raise
