"""Frozen, same-state replay of the development completions lost at 40k."""
import argparse
import json
import multiprocessing as mp
from pathlib import Path

import numpy as np
import torch

from tools.gfr1_remount_evaluate import dump, sha
from tools.gfr1_train_direct_only import install_guards
from tools.gfr2_teacher import make_env
from tools.gfr2_train_shared_bc import load_actor
from tools.gfr3_demo_transitions import pack_state, unpack_state
from tools.gfr4_common import require_memory_limit
from tools.gfr11_critic_repair import single_step
from tools.gfr14_collision_features import LocalGeometry
from tools.gfr19_continuation_fit import JointCritic
from tools.gfr20_structured_advantage import ScheduledCritic
from tools.gfr27_seed_pair import feature

ROOT = Path('outputs/gfr27_scratch_teacher_40k')
OUT = Path('outputs/gfr28_checkpoint_regression_20261201')
RECORDS = Path('outputs/gfr_recovery_imitation_gpu_20261130/records.json')


def read(path):
    return json.loads(path.read_text())


def inputs():
    records = {r['case']: r for r in read(RECORDS)}
    for seed, step in [(11, 10000), (23, 20000)]:
        folder = ROOT / f'seed_{seed}'
        before = {r['case']: r['B'] for r in read(folder / f'eval_{step}.json')}
        after = {r['case']: r['B'] for r in read(folder / 'eval_40000.json')}
        assert before.keys() == after.keys()
        for case, row in before.items():
            if row['full_task_complete'] and not after[case]['full_task_complete']:
                yield seed, step, records[case], row, after[case]


def actor_action(actor, obs, device):
    return actor(torch.as_tensor(obs, device=device)).cpu().numpy()


def trial(env, geometry, action):
    obs, _, done, info, passed = single_step(env, geometry, action)
    cand = env._last_direct_candidate
    return obs, done, info['termination'], passed, cand['q_next'].copy(), cand['d_actual_m']


def critic_scores(folder, milestones, device, features, actions):
    scores = []
    for step in milestones:
        twins = torch.nn.ModuleList([ScheduledCritic(JointCritic(device)).to(device) for _ in range(2)])
        saved = torch.load(folder / f'SAC_{step}.pt', map_location=device, weights_only=True)
        twins.load_state_dict(saved['critics'])
        twins.eval().requires_grad_(False)
        batches = []
        for idx in range(0, len(features), 128):
            x = torch.as_tensor(features[idx:idx+128], device=device)
            a = torch.as_tensor(actions[idx:idx+128], device=device)
            batches.append(torch.stack([torch.cat([q(x, a[:, version]) for q in twins], dim=1)
                                        for version in (0, 1)], dim=1).cpu().numpy())
        scores.append(np.concatenate(batches))
    return np.stack(scores, axis=1)  # time, critic checkpoint, actor checkpoint, Q head


def first_run(mask, width=1):
    matches = np.flatnonzero(np.convolve(mask.astype(int), np.ones(width, int), 'valid') == width)
    return int(matches[0] + 1) if len(matches) else None


@torch.inference_mode()
def replay(job):
    seed, early, rec, old_eval, new_eval = job
    stem = f"s{seed}__{rec['case'].replace('/', '__')}"
    install_guards()
    torch.set_num_threads(1)
    device = torch.device("cuda:0")
    assert sha(rec['true_model']) == rec['model_sha256'] and sha(rec['trajectory_path']) == rec['trajectory_sha256']
    folder = ROOT / f'seed_{seed}'
    actors = [load_actor(folder / f'B_{t}.pt', device) for t in (early, 40000)]
    env, cross = make_env(rec), make_env(rec)
    geometry = LocalGeometry(rec['true_model'])
    length = 2 * (len(env._traj['x']) - 1)
    prefix = new_eval['steps']
    states, features, actions, passed, post, clearance = [], [], [], [], [], []
    try:
        own_early_q, own_early_clear = [], []
        obs, _ = env.reset(seed=11, options={'trajectory_index': 0})
        for step in range(1, length+2):
            obs, done, stop, ok, q, d = trial(env, geometry, actor_action(actors[0], obs, device))
            if step <= prefix:
                own_early_q.append(q)
                own_early_clear.append(d)
            if done:
                break
        assert ok and stop == 'end' and step == old_eval['steps'], (stem, step, stop)
        obs, _ = env.reset(seed=11, options={'trajectory_index': 0})
        for step in range(1, prefix+1):
            state = pack_state(env)
            np.testing.assert_allclose(unpack_state(cross, state), obs, atol=1e-6, rtol=0)
            pair = np.asarray([actor_action(actor, obs, device) for actor in actors])
            states.append(state)
            features.append(feature(obs, geometry, length))
            actions.append(pair)
            _, _, _, ok0, q0, d0 = trial(cross, geometry, pair[0])
            obs, done, stop, ok1, q1, d1 = trial(env, geometry, pair[1])
            passed.append([ok0, ok1])
            post.append([q0, q1])
            clearance.append([d0, d1])
            assert done == (step == prefix) and ok1 == (step < prefix), (stem, step, stop)
        assert stop == new_eval['stop']
        np.testing.assert_allclose(d1, new_eval['rejected_candidate']['d_actual_m'], atol=1e-9, rtol=0)
        states, features, actions, passed, post, clearance = map(np.asarray, (states, features, actions, passed, post, clearance))
        scores = critic_scores(folder, [early, 40000], device, features, actions)
        lo = np.asarray(env.lookup.joint_lower).ravel()
        hi = np.asarray(env.lookup.joint_upper).ravel()
        own_early_q = np.array(own_early_q)
        joint = np.r_[post[-1, 1]-lo, hi-post[-1, 1]]
        if joint.min() < -1e-9:
            assert d1 >= env.d_safe
            side, idx = divmod(int(joint.argmin()), 14)
            name = ('L' if idx < 7 else 'R') + str(idx % 7 + 1) + (' upper' if side else ' lower')
            def margin(q):
                return (hi[idx]-q[..., idx] if side else q[..., idx]-lo[idx]) * 1000
            matched = margin(post)
            own = margin(own_early_q)
            threshold = 1.
        else:
            assert d1 < env.d_safe
            name = 'clearance'
            matched = (clearance - env.d_safe) * 1000
            own = (np.array(own_early_clear) - env.d_safe) * 1000
            threshold = .1
        qmin = scores.min(axis=-1)
        solvable = passed[:, 0] != passed[:, 1]
        def snapshot(idx):
            return dict(step=idx+1, actions=actions[idx].tolist(), passed=passed[idx].tolist(),
                        margin=matched[idx].tolist(), old_path_margin=float(own[idx]),
                        qmin=qmin[idx].tolist())
        branches = []
        for lead in [0, 1, 4, 16, 64]:
            idx = max(0, prefix - 1 - lead)
            if any(b['at'] == idx+1 for b in branches):
                continue
            observed = unpack_state(cross, states[idx])
            # Switch permanently to the early policy, capped 64 steps beyond the original refusal.
            last = min(length, prefix+64)
            for absolute in range(idx+1, last+1):
                observed, done, stop, ok, _, _ = trial(cross, geometry, actor_action(actors[0], observed, device))
                if done:
                    break
            branches.append(dict(at=idx+1, through=absolute if ok else absolute-1,
                                 stop=stop if done else 'cap', rejected=None if ok else absolute))
        drift = own - matched[:, 1]
        onset = first_run(drift >= threshold, 3)
        first_mismatch = first_run(solvable)
        correct = np.where(passed[:, 0, None], qmin[:, :, 0] > qmin[:, :, 1], qmin[:, :, 1] > qmin[:, :, 0])
        result = dict(seed=seed, early=early, case=rec['case'], old_full=old_eval['steps'], fail=prefix,
                      constraint=name, units='mm' if name=='clearance' else 'mrad', threshold=threshold,
                      first_action_delta=first_run(np.max(abs(actions[:,0]-actions[:,1]), axis=1)>1e-6),
                      drift=onset, first_mismatch=first_mismatch, mismatches=int(solvable.sum()),
                      correct=correct[solvable].sum(axis=0).tolist(), ties=(qmin[:,:,0]==qmin[:,:,1])[solvable].sum(axis=0).tolist(),
                      final=snapshot(prefix-1), initial=snapshot(0),
                      drift_snapshot=snapshot(onset-1) if onset else None,
                      mismatch_snapshot=snapshot(first_mismatch-1) if first_mismatch else None, branches=branches)
        np.savez_compressed(OUT / (stem+'.npz'), states=states, features=features, actions=actions, passed=passed,
                            q_heads=scores, candidate_joints=post, clearance=clearance, own_early_q=own_early_q,
                            own_early_clear=own_early_clear, margin=matched, own_early_margin=own)
        dump(OUT / (stem+'.json'), result)
        return stem
    finally:
        env.close()
        cross.close()


@torch.inference_mode()
def impulse(job):
    """Change one action, then immediately return control to the same frozen 40k Actor."""
    seed, early, rec, original, later = job
    stem = f"s{seed}__{rec['case'].replace('/', '__')}"
    with np.load(OUT / (stem + '.npz')) as data:
        states, actions, qmin = data['states'], data['actions'], data['q_heads'].min(axis=-1)
        final_feature, final_actions = data['features'][-1], actions[-1]
    install_guards()
    torch.set_num_threads(1)
    device = torch.device('cuda:0')
    actor = load_actor(ROOT / f'seed_{seed}' / 'B_40000.pt', device)
    env = make_env(rec)
    geometry = LocalGeometry(rec['true_model'])
    failure = later['steps']
    rows = []
    try:
        for at in sorted({max(1, failure - lead) for lead in (0, 1, 4, 16, 64)}):
            obs = unpack_state(env, states[at-1])
            np.testing.assert_allclose(actor_action(actor, obs, device), actions[at-1, 1], rtol=0, atol=1e-6)
            for pos in range(at, min(original['steps'], failure+64)+1):
                action = actions[at-1, 0] if pos == at else actor_action(actor, obs, device)
                obs, done, stop, ok, _, _ = trial(env, geometry, action)
                if done:
                    break
            rows.append(dict(at=at, through=pos if ok else pos-1, stop=stop if done else 'cap',
                             rejected=None if ok else pos, delta_accepted=(pos if ok else pos-1)-(failure-1),
                             q_early=qmin[at-1, 0].tolist(), q_late=qmin[at-1, 1].tolist()))
        # Finite moves towards the early action show whether the final Q preference is local.
        fractions = np.array([0, .01, .05, .1, .25, .5, .75, 1.], np.float32)
        blends = final_actions[1] + fractions[:, None]*(final_actions[0]-final_actions[1])
        blends[-1] = final_actions[0]
        pairs = np.stack((blends, np.broadcast_to(final_actions[1], blends.shape)), axis=1)
        features = np.repeat(final_feature[None], len(blends), axis=0)
        values = critic_scores(ROOT/f'seed_{seed}', [40000], device, features, pairs)[:, 0, 0].min(axis=-1)
        np.testing.assert_allclose(values[[0, -1]], qmin[-1, 1, ::-1], atol=1e-4, rtol=1e-5)
        ok = []
        for action in blends:
            unpack_state(env, states[-1])
            ok.append(trial(env, geometry, action)[3])
        dump(OUT / (stem + '.line.json'), dict(fraction=fractions.tolist(), q=values.tolist(), passed=ok))
        dump(OUT / (stem + '.impulse.json'), rows)
        return stem
    finally:
        env.close()


def write_report():
    manifest = read(OUT / 'manifest.json')
    rows = []
    for seed, case in manifest['cases']:
        stem = f"s{seed}__{case.replace('/', '__')}"
        record = read(OUT / (stem + '.json'))
        with np.load(OUT / (stem + '.npz')) as data:
            deficit = data['own_early_margin'] - data['margin'][:, 1]
            under = np.flatnonzero(deficit < record['threshold'])
            record['final_drift'] = (int(under[-1])+2 if len(under) else 1) if deficit[-1] >= record['threshold'] else None
            assert len(deficit) == record['fail'] and np.isfinite(data['q_heads']).all()
            assert np.all(data['passed'][:-1, 1]) and not data['passed'][-1, 1]
        record['impulse'] = read(OUT / (stem + '.impulse.json'))
        rows.append(record)
    def show(v):
        return '—' if v is None else str(v)
    def pair(v, digits=3):
        return ' / '.join(f'{x:.{digits}f}' for x in v)
    def vector(v):
        return '(' + ', '.join(f'{x:+.4f}' for x in v) + ')'
    def ident(r):
        return str(r['seed'])+' · '+r['case'].replace('development_', '').replace('traj_', '')
    def physical(r):
        return r['constraint'].replace('clearance', '净空').replace(' upper', ' 上限').replace(' lower',' 下限')
    lines = ['# 冻结 SAC 检查点的同状态回放',
             '', '回放覆盖种子 11 从 10k 到 40k、种子 23 从 20k 到 40k 所有从完整成功变为失败的开发案例。早期 Actor 从各自起点重新走完整条轨迹。40k 从相同起点重跑，并复现全部原始首次拒绝步。每次试验只提议一个动作，只验收一次，独立审计通过的动作。Actor 和 Critic 更新次数均为 0。', '',
             '## 偏离从哪一步可见', '',
             '步号从 1 起。沿两版 Actor 各自的轨迹，在同一任务进度比较最终触线的那项余量。将关节少 1 mrad 或净空少 0.1 mm、连续三步作为“首次少余量”的读数。“末段起点”从拒绝步向前找持续达到这个差值的第一步，可以晚于首次读数。两项读数均包含拒绝步候选端点或扫掠净空，属于描述指标。L、R 分别表示左臂和右臂。', '',
             '| 种子 · 安装/轨迹 | 早期全长 | 动作首异 | 首次少余量 | 末段起点 | 同状态验收首异 | 40k 首拒 | 触线项 |',
             '|---|---:|---:|---:|---:|---:|---:|---|']
    for r in rows:
        lines.append(f"| {ident(r)} | {r['old_full']} | {r['first_action_delta']} | {show(r['drift'])} | {show(r['final_drift'])} | {show(r['first_mismatch'])} | {r['fail']} | {physical(r)} |")
    lines += ['', '## 在 40k 首拒前的同一个完整状态，只换动作', '',
              '每格按早期动作 / 40k 动作排列。Q 取对应检查点两个在线 Critic 的较小值。动作是两个归一化冗余坐标。关节余量单位为 mrad，净空余量单位为 mm，相对 5 mm 安全线。负值表示候选动作越界。最后一列给出早期 Actor 始终自己走，在同一进度保有的余量。', '',
              '| 种子 · 安装/轨迹 | 早期动作 | 40k 动作 | 实际验收 | 早期 Q | 40k Q | 同状态余量 | 早期自身轨迹余量 |',
              '|---|---|---|---|---|---|---:|---:|']
    for r in rows:
        f = r['final']
        decisions = ' / '.join('过' if p else '拒' for p in f['passed'])
        lines.append(f"| {ident(r)} | {vector(f['actions'][0])} | {vector(f['actions'][1])} | {decisions} | {pair(f['qmin'][0],5)} | {pair(f['qmin'][1],5)} | {pair(f['margin'],4)} | {f['old_path_margin']:.4f} |")
    lines += ['', '## 拒绝前两种干预的结果', '',
              '从保存的 40k 状态分别做两次干预。一次让早期 Actor 持续接管，一次只换成早期动作一步、立即交还 40k。两者都遵循原验收。每格依次给出持续接管 / 仅换一步的结果。数字为首次拒绝步，“≥”表示通过观察上限，最多看到原拒绝后 64 步，“完成”表示走到整条轨迹的终点。若轨迹较短，向前 64 步的起点截在第 1 步。', '',
              '| 种子 · 安装/轨迹 | 提前 64 步 | 提前 16 步 | 提前 4 步 | 提前 1 步 | 原拒绝步 |',
              '|---|---|---|---|---|---|']
    def result(b):
        return '完成' if b['stop']=='end' else str(b['rejected']) if b['rejected'] else f"≥{b['through']}"
    for r in rows:
        sustained = {b['at']: b for b in r['branches']}
        impulse_trials = {b['at']: b for b in r['impulse']}
        t = [max(1,r['fail']-lead) for lead in (64,16,4,1,0)]
        lines.append('| ' + ident(r) + ' | ' + ' | '.join(result(sustained[i])+' / '+result(impulse_trials[i]) for i in t)+' |')
    lines += ['', '## 单步干预与 Q 偏好的核对', '',
              '在上述探针中，两种方案都由 40k 执行其余全部动作，仅第一步不同。只计最终连续通过步数有差别的探针，比较两版 Critic 更偏好的动作是否实际走得更远。每个探针属于同一批退化案例，结果是确定性续跑的进度，SAC 的 Q 目标还包含随机策略、熵、折扣及动作变化代价。', '',
              '| 种子 · 安装/轨迹 | 步数有差别的探针/总数 | 早期 Q 偏好较远 | 40k Q 偏好较远 |',
              '|---|---:|---:|---:|']
    for r in rows:
        active = [b for b in r['impulse'] if b['delta_accepted']]
        def aligned(key):
            return sum((b[key][0]-b[key][1])*b['delta_accepted']>0 for b in active)
        lines.append(f"| {ident(r)} | {len(active)}/{len(r['impulse'])} | {aligned('q_early')} | {aligned('q_late')} |")
    lines += ['', '## 拒绝位置附近的 Q', '',
              '固定最后一步的完整状态，沿“40k 动作到早期动作”的线段试探。每个点只验收一次，取 40k 双 Q 最小值。百分数表示沿这两个动作的差值移动了多少。', '',
              '| 种子 · 安装/轨迹 | 0% | 1% | 5% | 10% | 25% | 50% | 75% | 100% |',
              '|---|---|---|---|---|---|---|---|---|']
    for r in rows:
        stem = f"s{r['seed']}__{r['case'].replace('/', '__')}"
        probe = read(OUT / (stem+'.line.json'))
        cells = [f"{q:.4f} {'过' if p else '拒'}" for q,p in zip(probe['q'],probe['passed'])]
        lines.append('| '+ident(r)+' | '+' | '.join(cells)+' |')
    lines += ['', '原始 NPZ 按时间保存 40k 实际访问的完整起步状态、Actor 输入所用特征、两个动作、两组双 Q、两个候选的关节角和净空、真实验收，以及早期 Actor 独立轨迹在相同进度的关节角和净空。manifest.json 记录权重 SHA-256。']
    (OUT/'report.md').write_text('\n'.join(lines)+'\n')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--workers', type=int, default=3)
    parser.add_argument('--phase', choices=('replay', 'impulse', 'report'), default='replay')
    args = parser.parse_args()
    if args.phase == 'report':
        write_report()
        raise SystemExit(0)
    require_memory_limit()
    OUT.mkdir(parents=True, exist_ok=True)
    jobs = list(inputs())
    files = {str(p): sha(p) for seed,t in [(11,10000),(23,20000)] for n in [t,40000]
             for tag in ['B','SAC'] for p in [ROOT/f'seed_{seed}'/f'{tag}_{n}.pt']}
    if args.phase == 'impulse':
        assert files == read(OUT/'manifest.json')['checkpoints']
    else:
        dump(OUT/'manifest.json', dict(checkpoints=files, cases=[(j[0], j[2]['case']) for j in jobs],
                                   actor_updates=0, critic_updates=0, device=torch.cuda.get_device_name(0)))
    with mp.get_context('spawn').Pool(args.workers, maxtasksperchild=1) as pool:
        for stem in pool.imap_unordered(replay if args.phase == 'replay' else impulse, sorted(jobs, key=lambda j: j[4]['steps'])):
            print(stem, flush=True)
