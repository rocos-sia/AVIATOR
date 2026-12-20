"""Serial GFR42 kinematic benchmarks. Run from the worktree root.

Use timing, ladder or calib with --help. Simulator imports are deferred so
statistics, protocol generation and the CLI can be tested on a CPU-only host.
"""
from __future__ import annotations

import argparse
from array import array
from collections import Counter, defaultdict
import gc
import json
import os
from pathlib import Path
import sys
import time
from types import SimpleNamespace

import numpy as np
import torch

ROOT = Path(__file__).resolve().parents[2]
if not __package__:
    sys.path.insert(0, str(ROOT / 'hil-serl'))
    sys.path.insert(1, str(ROOT / 'hil-serl/examples'))

from tools import gfr41_diverse_env_sac as g41
from tools import gfr42_lite_a_sac as g42

DATA = ROOT / 'hil-serl/data/aviator'
BASE = ROOT / 'reference/rocos-mujoco/model/aviator.xml'
NETWORK = ('D', 'E', 'E_direct')
COMPONENTS = ('policy_ms', 'direct_ms', 'fallback_ms')
WARMUP = 50
SCALES = np.r_[np.tile([.0005]*3 + [np.deg2rad(.1)]*3, 3),
               np.tile([np.deg2rad(.25)] + [np.deg2rad(.1)]*3, 2)]
SINGLE_AXIS = {'trans_2mm': {0: .002}, 'rot_0.5deg': {5: np.deg2rad(.5)},
               'base_diff_2mm': {6: .001, 12: -.001}}


def bench_class():
    """Only DirectOnlyEnv's executor overrides need bypassing. Keep the entire
    SharedProposalEnv observation, transported chart and PilotEnv candidate MRO.
    """
    from tools.gfr2_shared_env import SharedProposalEnv
    from tools.gfr1_direct_only_env import DirectOnlyEnv
    from tools.gfr1_remount_evaluate import EvaluationEnv, GFRManifoldEnv, RepairedGFRManifoldEnv

    class BenchEnv(SharedProposalEnv):
        legacy_qp_step = EvaluationEnv.legacy_qp_step
        previous_action_step = EvaluationEnv.previous_action_step
        step = RepairedGFRManifoldEnv.step

        def action_step(self, raw, direct):
            # Same commit as EvaluationEnv.action_step. A rejected C/E trial
            # must not set DirectOnlyEnv's terminal flags or build a terminal obs.
            raw = np.asarray(raw, dtype=np.float64)
            if raw.shape != (2,) or not np.isfinite(raw).all() or np.any(np.abs(raw) > 1):
                raise ValueError('Invalid normalized proposal')
            first = None
            if direct:
                start = time.perf_counter_ns()
                first, _ = self._candidate(self._x, self._q, self._path_state(self._u)[1],
                                           raw*self.r_max, 1., self._previous_n, structured=False)
                if first['feasible']:
                    result = GFRManifoldEnv.step(self, raw, {'accepted': first, 'candidates': [first]})
                    self._repair_cycle += 1
                    self._repair_previous_raw = raw.astype(np.float32)
                    self.direct_ms = (time.perf_counter_ns() - start) / 1e6
                    return result, True, first
                self.direct_ms = (time.perf_counter_ns() - start) / 1e6
            start = time.perf_counter_ns()
            result = RepairedGFRManifoldEnv.step(self, raw)
            self.fallback_ms = (time.perf_counter_ns() - start) / 1e6
            return result, False if direct else None, first

        def method_step(self, method, policy=None):
            self.policy_ms = self.direct_ms = self.fallback_ms = 0.
            if method == 'A':
                start = time.perf_counter_ns()
                result, _ = self.legacy_qp_step()
                self.fallback_ms = (time.perf_counter_ns() - start) / 1e6
                return result, None, None
            if method in ('B', 'C'):
                raw = np.clip(self._r_prev / self.r_max, -1., 1.)
            elif method in NETWORK:
                start = time.perf_counter_ns()
                raw = policy(self)
                self.policy_ms = (time.perf_counter_ns() - start) / 1e6
            else:
                raise ValueError(method)
            if method == 'E_direct':
                start = time.perf_counter_ns()
                result = DirectOnlyEnv.action_step(self, raw, direct=True)
                self.direct_ms = (time.perf_counter_ns() - start) / 1e6
                return result
            return self.action_step(raw, direct=method in ('C', 'E'))

    return BenchEnv


def load_actor(path, device):
    checkpoint = torch.load(path, map_location='cpu', weights_only=True)
    if any(checkpoint.get(k) != v for k, v in g42.ACTOR_CONFIG.items()):
        raise ValueError(f'Incompatible Lite-A checkpoint: {path}')
    state = checkpoint['state_dict']
    actor = g42.LiteAGaussianActor(state['mean'], state['scale'])
    actor.load_state_dict(state, strict=True)
    return actor.to(device).eval().requires_grad_(False)


def frozen_policy(actor, geo, device):
    @torch.inference_mode()
    def infer(env):
        obs128 = env._get_obs()
        features = g42.actor_obs_from_env(obs128, geo)
        action = actor(torch.as_tensor(features, device=device))
        if device.type == 'cuda':
            torch.cuda.current_stream(device).synchronize()
        return action.cpu().numpy()
    return infer


def timed_step(env, method, policy):
    start = time.perf_counter_ns()
    result, direct, first = env.method_step(method, policy)
    total_ms = (time.perf_counter_ns() - start) / 1e6
    return result, direct, first, dict(total_ms=total_ms, policy_ms=env.policy_ms,
                                       direct_ms=env.direct_ms, fallback_ms=env.fallback_ms)


def audit_true_motion(env, true_audit, true_fk, x0, q0):
    """GFR1 residual-phase audit. The fixed LUT arm bounds and dt are common
    to all installations. Neither FK nor collision data comes from the controller.
    """
    from tools.gfr1_remount_evaluate import audit_motion

    view = SimpleNamespace(_x=env._x, _q=env._q, dt=env.dt, lookup=env.lookup, fk=true_fk)
    verdict = audit_motion(view, true_audit, x0, q0)
    reasons = verdict['violations']
    verdict.update(closure_rotation_deg=np.rad2deg(verdict['closure_rotation_rad']),
                   contact=bool(verdict['endpoint_contact'] or verdict['swept_contact']),
                   joint_limit='joint_limit' in reasons, joint_speed='joint_speed' in reasons)
    return verdict


def schedule(methods, seeds, index):
    """Rotate the complete case schedule so shared arms also run in late slots."""
    jobs = [(m, seed if m in NETWORK else None)
            for i, seed in enumerate(seeds) for m in methods if i == 0 or m in NETWORK]
    offset = index % len(jobs)
    return jobs[offset:] + jobs[:offset]


def reset(env, rec):
    # Only carry the controller's XML and measured initial state into reset.
    env._model_records = [dict(case=rec['case'], model=rec['estimated_model'],
                               estimated_model=rec['estimated_model'], valid=True,
                               trajectory_path=rec['trajectory_path'], initial_x=rec['initial_x'],
                               initial_q=rec['initial_q'])]
    obs, _ = env.reset(seed=11, options={'trajectory_index': 0})
    if str(env.model_path) != rec['estimated_model'] or obs.shape != (128,):
        raise ValueError('Unexpected reset model or observation')


def warmup(env, rec, method, policy):
    # A short episode or a first-step rejection still needs 50 invocations.
    done = True
    for _ in range(WARMUP):
        if done:
            reset(env, rec)
        (_, _, ended, truncated, _), _, _, _ = timed_step(env, method, policy)
        done = ended or truncated


def cycle_stats(values):
    a = np.asarray(values, dtype=float)
    if not a.size:
        return dict.fromkeys(('p50', 'p95', 'p99', 'mean', 'max', 'over_5ms_rate'))
    p50, p95, p99 = np.percentile(a, [50, 95, 99]).tolist()
    return dict(p50=p50, p95=p95, p99=p99, mean=float(a.mean()), max=float(a.max()),
                over_5ms_rate=float((a > 5).mean()))


def rollout(env, rec, method, seed, policy, true_audit, true_fk, rules):
    times = array('d')
    row = dict(case=rec['case'], group=rec['group'], installation=rec['true_model'],
               method=method, seed=seed, valid=rec['valid'], completed=False,
               termination='initialization_invalid', violations=[], audited_steps=0,
               direct_steps=0, direct_trials=0, fallback_steps=0, slowed_steps=0,
               min_clearance_mm=None, max_closure_mm=None, max_closure_deg=None,
               component_sum_ms=dict.fromkeys(COMPONENTS, 0.), _times=times)
    if rec['valid']:
        reset(env, rec)
        duration = (len(env._traj['x']) - 1) * env.traj_dt
        budget = int(np.floor(rules['simulation_duration_ratio_max'] * duration / env.dt + 1e-8))
        row['termination'] = 'simulation_duration_limit'
        for _ in range(budget):
            x0, q0 = env._x.copy(), env._q.copy()
            result, direct, first, costs = timed_step(env, method, policy)
            _, _, done, truncated, info = result
            times.append(costs['total_ms'])
            for key in COMPONENTS:
                row['component_sum_ms'][key] += costs[key]
            beta = info['beta_executed']
            row['direct_trials'] += int(direct is not None)
            row['direct_steps'] += int(bool(direct))
            row['fallback_steps'] += int(direct is False and method != 'E_direct')
            row['slowed_steps'] += int(0 < beta < 1)
            if beta > 0:
                audit = audit_true_motion(env, true_audit, true_fk, x0, q0)
                row['audited_steps'] += 1
                clearance = 1000 * min(audit['endpoint_clearance_m'], audit['swept_clearance_m'])
                if row['min_clearance_mm'] is None or clearance < row['min_clearance_mm']:
                    row['min_clearance_mm'] = float(clearance)
                row['max_closure_mm'] = max(row['max_closure_mm'] or 0.,
                                            float(np.max(audit['closure_translation_m'])) * 1000)
                row['max_closure_deg'] = max(row['max_closure_deg'] or 0.,
                                             float(np.max(audit['closure_rotation_deg'])))
                if audit['violations']:
                    row.update(termination='audit_failed', violations=audit['violations'], failed_audit=audit)
                    break
            if done or truncated:
                row['termination'] = info['termination']
                row['completed'] = info['termination'] == 'end'
                if method == 'E_direct' and not direct:
                    row['failure_kind'] = g42.failure_kind({'rejected_candidate': first})
                break
    row.update(steps=len(times), total_ms=sum(times), cycle_ms=cycle_stats(times))
    return row


def read_records(path):
    payload = json.loads(path.read_text())
    records = payload['records'] if isinstance(payload, dict) else payload
    if not records or len({r['case'] for r in records}) != len(records):
        raise ValueError(f'Empty or duplicate cases in {path}')
    return records


def locked(path, size, group):
    records = read_records(path)
    if len(records) != size:
        raise ValueError(f'Expected {size} cases in {path}')
    for r in records:
        if not r['true_model'] == r['estimated_model'] == r['model']:
            raise ValueError(f'Expected exact calibration in {path}')
        r['group'] = group
    return records


def ladder_parameters(multipliers, include_single_axis, count, seed):
    """Match directions across tiers. X, yaw and differential X follow N16
    axes on GFR2's wheel and arm bases. The differential is L minus R.
    """
    directions = np.random.default_rng(seed).uniform(-1, 1, (count, 26))
    for m in multipliers:
        yield f'{m:g}x', directions * SCALES * m
    if include_single_axis:
        for label, mask in SINGLE_AXIS.items():
            vector = np.zeros(26)
            for i, value in mask.items():
                vector[i] = value
            yield label, directions[:, :1] * vector


def ladder_records(args, env, g2, directory):
    sources = [args.pool, args.dataset / 'development.json', args.dataset / 'heldout.json']
    manifests = [read_records(p) for p in sources]
    excluded = {key: set().union(*(g41._signatures(rows, key) for rows in manifests))
                for key in g41.SIGNATURES}
    used = {Path(r['trajectory_path']).name for r in manifests[-1]}
    paths = {}
    seen = set(excluded['trajectory_signature'])
    for path in sorted((DATA / 'trajectory_source/trajs/test').glob('*.npz')):
        if path.name in used:
            continue
        signature = g2.trajectory_signature(path)
        if signature not in seen:
            paths[path] = signature
            seen.add(signature)
        if len(paths) == args.trajs_per_install:
            break
    if len(paths) != args.trajs_per_install:
        raise ValueError('Insufficient distinct unseen test trajectories')
    records = []
    tiers = ladder_parameters(args.multipliers, args.include_single_axis, args.installs_per_tier, args.pool_seed)
    for label, parameters in tiers:
        for i, theta in enumerate(parameters):
            name = f'{label}_{i:02d}'
            model = directory / f'{name}.xml'
            g2.perturb_model(BASE, model, theta)
            local = g2.initialize(env, list(paths), [(name, model, 0.)])
            if Counter(Path(r['trajectory_path']) for r in local) != Counter(paths.keys()):
                raise ValueError(f'Incomplete initialization: {name}')
            geometry = g2.geometry_signature(env.fk.model)
            for rec in local:  # Keep every invalid start, including its signatures.
                rec.update(group=label, parameters=theta.tolist(), true_model=str(model),
                           estimated_model=str(model), geometry_signature=geometry,
                           trajectory_signature=paths[Path(rec['trajectory_path'])])
            records.extend(local)
            gc.collect()
    g41.verify_no_leakage(records, excluded)
    overlaps = {str(path): {key: len(g41._signatures(rows, key) & g41._signatures(records, key))
                            for key in g41.SIGNATURES} for path, rows in zip(sources, manifests)}
    return records, overlaps


def calibration_records(args, heldout, g2, directory):
    # Same measured start and same residual direction per installation at
    # every level. Only installation poses vary, grasp targets stay fixed.
    models = sorted({r['true_model'] for r in heldout})
    draws = np.random.default_rng(args.calib_seed).uniform(-1, 1, (len(models), 18))
    records = []
    for m in args.residual_multipliers:
        for i, source in enumerate(models):
            delta = np.r_[draws[i] * SCALES[:18] * m, np.zeros(8)]
            estimate = source
            if m:
                estimate = str(directory / f'estimate_{m:g}x_{i:02d}.xml')
                # GFR2 composes with existing poses and sets absolute compiler.meshdir.
                g2.perturb_model(Path(source), Path(estimate), delta)
            for rec in heldout:
                if rec['true_model'] == source:
                    records.append(dict(rec, group=f'{m:g}x', model=estimate, estimated_model=estimate,
                                        residual=delta.tolist()))
    return records


def prepare(args, env, g2):
    if args.command == 'timing':
        records = []
        for split in args.splits:
            rows = (locked(args.paired / 'records.json', 16, 'development') if split == 'dev'
                    else locked(args.dataset / 'heldout.json', 8, 'heldout'))
            records.extend(rows)
        return records[:args.max_cases], {}
    directory = args.out.resolve() / 'models'
    directory.mkdir()
    if args.command == 'ladder':
        return ladder_records(args, env, g2, directory)
    heldout = locked(args.dataset / 'heldout.json', 8, 'heldout')
    return calibration_records(args, heldout, g2, directory), {}


def ratio(n, d):
    return n/d if d else None


def summarize(rows):
    n = len(rows)
    valid = sum(r['valid'] for r in rows)
    completed = [r['total_ms'] for r in rows if r['completed']]
    audited = sum(r['audited_steps'] for r in rows)
    failed = sum(bool(r['violations']) for r in rows)
    times = np.concatenate([np.asarray(r['_times']) for r in rows])
    p = [r['direct_steps']/r['direct_trials'] for r in rows if r['direct_trials']]
    fallback = [r['fallback_steps']/r['direct_trials'] for r in rows if r['direct_trials']]

    def extreme(key, func):
        return func((r[key] for r in rows if r[key] is not None), default=None)

    return dict(episodes=n, valid=valid, valid_rate=valid/n, completed=len(completed),
                completion_rate=len(completed)/n, completion_given_valid=ratio(len(completed), valid),
                violations=failed, violation_rate=failed/n, violation_per_audited_step=ratio(failed, audited),
                violation_reasons=dict(Counter(v for r in rows for v in r['violations'])),
                terminations=dict(Counter(r['termination'] for r in rows)),
                p=ratio(sum(p), len(p)), rejection_rate=ratio(sum(1-v for v in p), len(p)),
                fallback_rate=ratio(sum(fallback), len(fallback)),
                slowed_rate=ratio(sum(r['slowed_steps'] for r in rows), audited),
                steps=len(times), audited_steps=audited, cycle_ms=cycle_stats(times),
                component_mean_ms={k: ratio(sum(r['component_sum_ms'][k] for r in rows), len(times))
                                   for k in COMPONENTS},
                trajectory_median_ms=float(np.median(completed)) if completed else None,
                trajectory_mean_ms=ratio(sum(completed), len(completed)),
                min_clearance_mm=extreme('min_clearance_mm', min),
                max_closure_mm=extreme('max_closure_mm', max),
                max_closure_deg=extreme('max_closure_deg', max))


def bootstrap_median(clusters, draws=5000, seed=42):
    """Resample installations with all their matched trajectories and seeds."""
    if not clusters:
        return None, None
    block = np.full((len(clusters), max(map(len, clusters))), np.nan)
    for i, values in enumerate(clusters):
        block[i, :len(values)] = values
    rng = np.random.default_rng(seed)
    sample = rng.integers(len(block), size=(draws, len(block)))
    medians = np.nanmedian(block[sample].reshape(draws, -1), axis=1)
    return float(np.nanmedian(block)), np.percentile(medians, [2.5, 97.5]).tolist()


def paired(rows, baseline):
    index = {(r['group'], r['case'], r['seed']): r for r in rows if r['method'] == baseline}
    clusters = defaultdict(list)
    base_ms = e_ms = 0.
    count = 0
    for e in rows:
        if e['method'] != 'E' or not e['completed']:
            continue
        seed = e['seed'] if baseline == 'D' else None
        base = index.get((e['group'], e['case'], seed))
        if base is None or not base['completed']:
            continue
        clusters[e['installation']].append(base['total_ms'] - e['total_ms'])
        base_ms += base['total_ms']
        e_ms += e['total_ms']
        count += 1
    median, ci = bootstrap_median(list(clusters.values()))
    return dict(pairs=count, installations=len(clusters), median_saved_ms=median,
                ci95_ms=ci, speedup=ratio(base_ms, e_ms))


def aggregate(args, episodes):
    buckets = defaultdict(list)
    for row in episodes:
        buckets[row['group']].append(row)
    if args.command == 'timing':
        buckets['combined'] = episodes
    results = {}
    for label, bucket in buckets.items():
        methods = {m: [r for r in bucket if r['method'] == m] for m in args.methods}
        baselines = [m for m in ('A', 'C', 'D') if m in methods and 'E' in methods]
        per_seed = {}
        for seed in args.seeds:
            subset = [r for r in bucket if r['seed'] in (None, seed)]
            per_seed[str(seed)] = dict(
                methods={m: summarize([r for r in methods[m] if r['seed'] == seed])
                         for m in methods if m in NETWORK},
                paired={m: paired(subset, m) for m in baselines})
        results[label] = dict(cases=len({(r['group'], r['case']) for r in bucket}),
                              methods={m: summarize(rows) for m, rows in methods.items()},
                              paired={m: paired(bucket, m) for m in baselines}, per_seed=per_seed)
    return results


def report(command, groups):
    def number(v):
        return '—' if v is None else f'{v:.3f}'

    def pct(v):
        return '—' if v is None else f'{v:.2%}'

    def fraction(s, conditional=False):
        d = s['valid'] if conditional else s['episodes']
        return f"{s['completed']}/{d} ({pct(ratio(s['completed'], d))})" if d else '—'

    def table(header, rows):
        lines.extend(['| ' + ' | '.join(header) + ' |', '|' + '---|'*len(header)])
        lines.extend('| ' + ' | '.join(map(str, row)) + ' |' for row in rows)
        lines.append('')

    title = {'timing': '全链路计时', 'ladder': '安装误差阶梯', 'calib': '标定残差压力测试'}
    lines = [f'# GFR42 {title[command]}', '',
             '完成要求到达终点且真实审计零违约。首次真实违约即停。审计违约率按全部分配回合计。',
             '无策略基线每例各运行一次。策略方法汇总各训练种子。计时排除预热、独立审计与写盘。',
             '周期统计合并全部尝试步，整轨耗时取成功轨迹。— 表示不适用或无样本。', '']
    if command == 'calib':
        lines += ['1× 为轮盘及两臂基座各轴 ±0.5 mm、±0.1°，抓握点固定。保留原始关节起点。', '']
        table(['残差', '方法', '真实零违约完成', '真实违约回合', '违约率', '最小净空 mm',
               '最大闭合 mm', '最大闭合 °', '周期 P95 ms'],
              ([label, m, fraction(s), s['violations'], pct(s['violation_rate']),
                number(s['min_clearance_mm']), number(s['max_closure_mm']), number(s['max_closure_deg']),
                number(s['cycle_ms']['p95'])]
               for label, group in groups.items() for m, s in group['methods'].items()))
        return '\n'.join(lines)
    lines += ['p 与回退率按有直接试算的回合等权平均。E_direct 拒绝即停，1−p 为拒绝率。降速率按已执行步计。',
              '只配对双方完成的同案例同种子整轨。加速比为配对总耗时之比。95% 区间按安装分簇重采样 5000 次。', '']
    if command == 'ladder':
        lines += ['1× 沿用 GFR2 的 26 维包络。单轴档为轮盘 X、轮盘偏航和基座 X 差动（左右各半）。',
                  '与 train_pool、development、heldout 的几何和轨迹签名重合均为 0。', '']
        overview = []
        rows = []
        for label, group in groups.items():
            methods = group['methods']
            e = methods.get('E', {})
            overview.append([label, pct(next(iter(methods.values()))['valid_rate']),
                             *(pct(methods.get(m, {}).get('completion_rate')) for m in ('A', 'E_direct', 'E')),
                             pct(e.get('p')), pct(e.get('fallback_rate')), number(e.get('cycle_ms', {}).get('p95')),
                             number(e.get('trajectory_median_ms')), number(group['paired'].get('A', {}).get('speedup'))])
            for method, s in group['methods'].items():
                entries = [(seed, data['methods'][method], data['paired'])
                           for seed, data in group['per_seed'].items() if method in data['methods']]
                for seed, item, pairs in entries or [('共享', s, {})]:
                    speedup = pairs.get('A', {}).get('speedup') if method == 'E' else None
                    rows.append([label, method, seed, f"{item['valid']}/{item['episodes']} ({pct(item['valid_rate'])})",
                                 fraction(item), fraction(item, True), pct(item['p']), pct(item['fallback_rate']),
                                 number(item['cycle_ms']['p95']), number(item['trajectory_median_ms']), number(speedup)])
        table(['档位', '有效起点', 'A 完成', 'E_direct 完成', 'E 完成', 'E 首过', 'E 回退',
               'E 周期 P95 ms', 'E 整轨中位 ms', 'A/E'], overview)
        lines += ['## 各种子完成率与耗时', '']
        table(['档位', '方法', '种子', '有效起点', '总完成', '有效起点完成', 'p', '回退率',
               '周期 P95 ms', '整轨中位 ms', 'A/E'], rows)
        return '\n'.join(lines)
    for label, group in groups.items():
        lines += [f"## {label} · {group['cases']} 例", '']
        table(['方法', '完成', '审计违约回合', 'p', '1−p', '回退率', '降速率', '整轨均值 ms', '整轨中位 ms'],
              ([m, fraction(s), s['violations'], pct(s['p']), pct(s['rejection_rate']), pct(s['fallback_rate']),
                pct(s['slowed_rate']), number(s['trajectory_mean_ms']), number(s['trajectory_median_ms'])]
               for m, s in group['methods'].items()))
        table(['方法', 'P50 ms', 'P95 ms', 'P99 ms', 'Mean ms', 'Max ms', '>5 ms',
               'policy ms', 'direct ms', 'fallback ms'],
              ([m, *(number(s['cycle_ms'][k]) for k in ('p50', 'p95', 'p99', 'mean', 'max')),
                pct(s['cycle_ms']['over_5ms_rate']), *(number(s['component_mean_ms'][k]) for k in COMPONENTS)]
               for m, s in group['methods'].items()))
        if group['paired']:
            table(['整轨配对', '配对数', '中位节省 ms', '95% CI ms', '加速比'],
                  ([f'{m} − E', p['pairs'], number(p['median_saved_ms']),
                    ' / '.join(map(number, p['ci95_ms'])) if p['ci95_ms'] else '—',
                    f"{m}/E {number(p['speedup'])}"] for m, p in group['paired'].items()))
    return '\n'.join(lines)


def backend():
    from tools import gfr2_prepare_shared as g2, gfr27_seed_pair as g27
    from tools.gfr1_remount_evaluate import CollisionChecker, RULES, use_projector
    from tools.validate_differential_lift import AviatorClosure

    if g2.ROOT != ROOT:
        raise ValueError('GFR2 must resolve meshdir in the same worktree')
    return SimpleNamespace(env=bench_class(), g2=g2, geo=g27.LocalGeometry, audit=CollisionChecker,
                           fk=AviatorClosure, projector=use_projector, rules=RULES)


def evaluate(args, env, api, records, actors, device):
    by_model = defaultdict(list)
    for rec in records:
        by_model[rec['estimated_model'], rec['true_model']].append(rec)
    episodes, warmed = [], set()
    index = 0
    for (estimate, truth), group in by_model.items():
        geo = true_audit = true_fk = None
        policies = {}
        try:
            if any(rec['valid'] for rec in group):
                env._set_model(estimate)
                gc.collect()
                if actors:
                    geo = api.geo(estimate)
                    policies = {seed: frozen_policy(actor, geo, device) for seed, actor in actors.items()}
                true_audit = api.audit(truth)
                true_fk = api.fk(truth)
            for rec in group:
                order = schedule(args.methods, args.seeds, index)
                for method, seed in order:
                    if rec['valid'] and (method, seed) not in warmed:
                        warmup(env, rec, method, policies.get(seed))
                        warmed.add((method, seed))
                for method, seed in order:
                    episodes.append(rollout(env, rec, method, seed, policies.get(seed),
                                            true_audit, true_fk, api.rules))
                index += 1
                print(rec['group'], rec['case'], 'episodes', len(episodes), flush=True)
        finally:
            policies.clear()
            del geo, true_audit, true_fk
            gc.collect()
    return episodes


def arguments(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    timing, ladder, calib = [commands.add_parser(name) for name in ('timing', 'ladder', 'calib')]
    for sub, name, methods in [(timing, 'timing', ['A', 'C', *NETWORK]),
                               (ladder, 'ladder', ['A', 'E', 'E_direct']), (calib, 'calib', ['A', 'E'])]:
        sub.add_argument('--model-dir', type=Path, default=g42.OUTPUT)
        sub.add_argument('--step', type=int, default=40000)
        sub.add_argument('--seeds', type=int, nargs='+', default=[11, 23, 47])
        sub.add_argument('--methods', nargs='+', choices=('A', 'B', 'C', *NETWORK), default=methods)
        sub.add_argument('--out', type=Path, default=Path('outputs/gfr42_benchmark') / name)
        sub.add_argument('--cpu', type=int, help='Optional logical CPU to pin this process to')
        sub.add_argument('--device', choices=('cpu', 'cuda'), default='cpu')
        sub.add_argument('--dataset', type=Path, default=g41.ORIGINAL / 'gfr_shared_distill_gpu_20261126/dataset')
    timing.add_argument('--paired', type=Path, default=g41.PAIRED)
    timing.add_argument('--splits', nargs='+', choices=('dev', 'heldout'), default=['dev', 'heldout'])
    timing.add_argument('--max-cases', type=int, help='Limit total cases across requested splits')
    ladder.add_argument('--pool', type=Path, default=g42.POOL)
    ladder.add_argument('--multipliers', type=float, nargs='+', default=[1, 2, 4, 6, 10])
    ladder.add_argument('--include-single-axis', action=argparse.BooleanOptionalAction, default=True)
    ladder.add_argument('--installs-per-tier', type=int, default=8)
    ladder.add_argument('--trajs-per-install', type=int, default=2)
    ladder.add_argument('--pool-seed', type=int, default=20261221)
    calib.add_argument('--residual-multipliers', type=float, nargs='+', default=[0, .2, .5, 1., 2.])
    calib.add_argument('--calib-seed', type=int, default=20261222)
    args = parser.parse_args(argv)
    for key in ('step', 'max_cases', 'installs_per_tier', 'trajs_per_install'):
        if getattr(args, key, None) is not None and getattr(args, key) < 1:
            parser.error(f'{key} must be positive')
    for key in ('seeds', 'methods', 'splits'):
        values = getattr(args, key, [])
        if len(set(values)) != len(values):
            parser.error(f'Duplicate {key}')
    levels = getattr(args, 'multipliers', getattr(args, 'residual_multipliers', []))
    if (any(not np.isfinite(m) or m < 0 or (args.command == 'ladder' and not m) for m in levels)
            or len({f'{m:g}' for m in levels}) != len(levels)):
        parser.error('Invalid or duplicate levels')
    return args


def main(argv=None):
    args = arguments(argv)
    if args.cpu is not None:
        os.sched_setaffinity(0, {args.cpu})
    torch.set_num_threads(1)
    if os.getenv('AVIATOR_REPAIRED_TRACE_DIR'):
        raise ValueError('Disable AVIATOR_REPAIRED_TRACE_DIR for timing without file I/O')
    api = backend()
    device = torch.device(args.device)
    actors = {}
    if set(args.methods).intersection(NETWORK):
        actors = {s: load_actor(args.model_dir / f'seed_{s}/B_{args.step:05}.pt', device) for s in args.seeds}
    args.out.mkdir(parents=True, exist_ok=True)
    env = api.env(str(DATA / 'manifold_phi_stale_pitch-10deg'), str(BASE), str(DATA / 'trajectory_source'))
    try:
        with api.projector('combined'):
            records, overlaps = prepare(args, env, api.g2)
            episodes = evaluate(args, env, api, records, actors, device)
    finally:
        env.close()
    groups = aggregate(args, episodes)
    for row in episodes:
        del row['_times']
    settings = {k: str(v) if isinstance(v, Path) else v for k, v in vars(args).items()}
    result = dict(settings=settings, warmup_steps=WARMUP, records=records, signature_overlaps=overlaps,
                  episodes=episodes, groups=groups)
    api.g2.dump(args.out / f'{args.command}_results.json', result)
    (args.out / f'{args.command}_report.md').write_text(report(args.command, groups), encoding='utf-8')
    return result


if __name__ == '__main__':
    main()
