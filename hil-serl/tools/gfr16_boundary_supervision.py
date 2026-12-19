"""Matched GPU comparison of independently scheduled and same-state passing anchors."""
import argparse
import json
from pathlib import Path
import time

import numpy as np
import torch
from torch.nn import functional as F

from tools.gfr1_remount_evaluate import dump, sha
from tools.gfr2_train_shared_bc import cuda_device
from tools.gfr3_train_sac_demo import fingerprint
from tools.gfr4_common import demonstrations, require_memory_limit
from tools.gfr11_success_strata import GoalPool
from tools.gfr14_critic_ablation import augment_datasets
from tools.gfr14_prepare_critic_data import load_raw, read_npz
from tools.gfr15_failure_supervision import FailureAnchorPool, gate, labels, metrics, new_probe

UPDATES = 10000
SEEDS = (11, 23, 47)
MODES = ('independent', 'same_state')


def batch_plan(seed, weights, groups, goals, failures, pair_mask):
    rng = np.random.default_rng(seed)
    failure_rng = np.random.default_rng(seed+1)
    goal_rng = np.random.default_rng(seed+2)
    plan = {k: [] for k in ('teacher','replay','fit','goals','failure')}
    # Draw once, then both arms consume the same saved indices.
    for _ in range(UPDATES):
        plan['teacher'].append(torch.multinomial(weights, 128, replacement=True))
        plan['replay'].append(rng.integers(60000, size=96))
        selected = rng.integers(len(groups), size=32)
        plan['fit'].append([rng.integers(groups[i]['start'], groups[i]['end']) for i in selected])
        plan['goals'].append(goals.sample(goal_rng, 32))
        plan['failure'].append(failures.sample(failure_rng)[0])
    plan['teacher'] = torch.stack(plan['teacher']).cpu().numpy()
    plan = {k: np.asarray(v) for k,v in plan.items()}
    fail = plan['failure']
    paired = np.where(pair_mask[fail], fail, -1)
    independent = paired.copy()
    perm_rng = np.random.default_rng(seed+100)
    fit_count = len(failures.rows['fit'])
    for mask in ((paired>=0)&(paired<fit_count), paired>=fit_count):
        independent[mask] = perm_rng.permutation(paired[mask])
    np.testing.assert_array_equal(paired>=0, independent>=0)
    np.testing.assert_array_equal(paired>=fit_count, independent>=fit_count)
    np.testing.assert_array_equal(np.sort(paired.ravel()), np.sort(independent.ravel()))
    assert (paired>=0).any(axis=1).all()
    plan['same_state'] = paired
    plan['independent'] = independent
    return plan


def evaluate(net, data, raw, joint_masks, case_lookup):
    result = {}
    predictions = {}
    for name in ('fit','replay','goals','six_old_goals','fresh_test','fresh_development','passing'):
        x, act, label = data[name]
        with torch.no_grad():
            prob = torch.cat([net(x[i:i+4096], act[i:i+4096]).sigmoid()
                              for i in range(0,len(x),4096)]).ravel().cpu().numpy()
        y = label.ravel().cpu().numpy().astype(bool)
        predictions[name] = prob
        row = dict(overall=metrics(prob, y))
        if name in joint_masks:
            mask = joint_masks[name]
            row['by_failure_type'] = {reason:metrics(prob[m], y[m]) for reason,m in mask.items()}
        if name in case_lookup:
            group = raw[name]['group']
            cases = np.array([case_lookup[name][g] for g in group])
            row['by_case'] = {case:metrics(prob[cases==case],y[cases==case]) for case in sorted(set(cases))}
            row['by_state'] = {str(g):metrics(prob[group==g],y[group==g]) for g in np.unique(group)}
            rank = int(.01*np.count_nonzero(~y))
            cutoff = np.nextafter(np.sort(prob[~y].astype(float))[::-1][rank], np.inf)
            row['diagnostic_recall_at_1pct_false_reject'] = metrics(prob, y, cutoff)['failure_recall']
        result[name] = row
    return result, predictions


def fit_arm(net, train, data, failures, positives, mode, seed, out):
    opt = torch.optim.Adam(net.parameters(), lr=3e-4)
    started = time.perf_counter()
    with (out/'learning.jsonl').open('x', buffering=1) as log:
        for i in range(UPDATES):
            teacher, replay, fit, goals, failure, positive = (
                train[k][i] for k in ('teacher', 'replay', 'fit', 'goals', 'failure', mode))
            ordinary = tuple(torch.cat((data['teacher'][j][teacher], data['replay'][j][replay],
                                       data['fit'][j][fit])) for j in range(3))
            # Store unavailable entries at index 0 for gathering, then mask them
            # so they contribute neither loss nor gradient in either arm.
            positive_batch = tuple(t[positive.clamp_min(0)] for t in positives)
            blocks = (ordinary, tuple(t[failure] for t in failures),
                      tuple(t[goals] for t in data['goals']), positive_batch)
            x,action,labels_ = (torch.cat(v) for v in zip(*blocks))
            losses = F.binary_cross_entropy_with_logits(net(x, action), labels_, reduction='none')
            ordinary_loss = losses[:256].mean()
            failure_loss = losses[256:288].mean()
            goal_loss = losses[288:320].mean()
            available = positive>=0
            passing_loss = (losses[320:,0]*available).sum()/available.sum()
            loss = ordinary_loss+failure_loss+goal_loss+passing_loss
            opt.zero_grad(set_to_none=True)
            loss.backward()
            torch.nn.utils.clip_grad_norm_(net.parameters(),10.,error_if_nonfinite=True)
            opt.step()
            if (i+1)%1000==0:
                row = dict(seed=seed, arm=mode, update=i+1, elapsed_s=time.perf_counter()-started,
                           ordinary_bce=float(ordinary_loss.detach()), failure_bce=float(failure_loss.detach()),
                           passing_bce=float(passing_loss.detach()), goal_bce=float(goal_loss.detach()))
                print(json.dumps(row),flush=True)
                log.write(json.dumps(row)+'\n')
                dump(out.parent.parent/'status.json',dict(phase='gpu_training',**row,actor_updates=0,td_updates=0))
    return time.perf_counter()-started


def main(a):
    require_memory_limit()
    a.output.mkdir(parents=True,exist_ok=False)
    device = cuda_device()
    data_status = json.loads((a.pairs/'status.json').read_text())
    assert data_status['phase']=='ready'
    pairs = read_npz(a.pairs/'pairs.npz')
    raw, _ = load_raw(a)
    audit_files = [a.pairs/'pairs.npz', a.pairs/'protocol.json', a.geometry/'geometry_cache.npz',
                   a.geometry/'local_geometry/critic_final.pt', a.repair/'data/fit.npz',
                   a.repair/'data/fresh_test.npz', a.repair/'data/fresh_development.npz',
                   a.repair/'data/fit_groups.json', a.repair/'data/development_groups.json',
                   a.artifacts/'bc/online_replay.npz', a.success/'all_training_goals.npz',
                   a.success/'goal_provenance.json', a.coverage/'data/transitions.npz',
                   a.coverage/'data/groups.json', Path(__file__)]
    audit_files.extend(sorted((a.artifacts/'demonstrations').glob('*.npz')))
    frozen = {str(p.resolve()):sha(p) for p in audit_files}
    pairing_protocol = json.loads((a.pairs/'protocol.json').read_text())
    assert frozen[str((a.repair/'data/fit.npz').resolve())] == pairing_protocol['fit_sha256']
    assert frozen[str((a.artifacts/'bc/online_replay.npz').resolve())] == pairing_protocol['replay_sha256']
    pass_obs = np.concatenate((raw['fit']['observations'][pairs['fit_failure_indices']],
                               raw['replay']['observations'][pairs['replay_failure_indices']]))
    train_state_keys = {o.tobytes() for source in ('fit','replay','teacher','goals')
                        for o in raw[source]['observations']}
    for name in ('fresh_test', 'fresh_development'):
        assert not any(o.tobytes() in train_state_keys for o in raw[name]['observations'])
    raw['passing'] = dict(observations=pass_obs, actions=pairs['actions'])
    data = augment_datasets(raw, a.geometry/'geometry_cache.npz')
    data = {name: (torch.as_tensor(d['observations'],device=device),
                   torch.as_tensor(d['actions'],device=device),
                   torch.as_tensor((np.zeros(len(d['actions']),np.float32) if name=='passing' else labels(d))[:,None],device=device))
            for name,d in data.items()}
    positives = data['passing']
    data['passing'] = tuple(t[pairs['available']] for t in positives)
    groups = json.loads((a.repair/'data/fit_groups.json').read_text())
    goal_provenance = json.loads((a.success/'goal_provenance.json').read_text())['records']
    goal_pool = GoalPool(raw['goals'],goal_provenance)
    demo = demonstrations(a.artifacts, device)
    weights = demo.weights.clone()
    del demo
    cov = read_npz(a.coverage/'data/transitions.npz',
        ('group','observations','actions','failure_joint','failure_clearance'))
    fresh = raw['fresh_test']
    idx = np.flatnonzero(np.isin(cov['group'],np.unique(fresh['group'])))
    for key in ('observations','actions'):
        np.testing.assert_array_equal(cov[key][idx],fresh[key])
    joint = cov['failure_joint'][idx].astype(bool)
    clearance = cov['failure_clearance'][idx].astype(bool)
    joint_masks = {'fresh_test':dict(joint_only=joint&~clearance,clearance_only=clearance&~joint,both=joint&clearance)}
    case_lookup = {'fresh_test':{g['id']:g['case'] for g in json.loads((a.coverage/'data/groups.json').read_text())},
                   'fresh_development':{g['id']:g['case'] for g in json.loads((a.repair/'data/development_groups.json').read_text())}}
    checkpoint = torch.load(a.geometry/'local_geometry/critic_final.pt',map_location=device,weights_only=True)
    dump(a.output/'protocol.json', dict(updates=UPDATES,seeds=SEEDS,gpu=torch.cuda.get_device_name(),
        modes=MODES, frozen_inputs=frozen, paired_sources=data_status,
        optimizer='Adam 3e-4, gradient norm10', objective='Four BCE means coefficient1 (ordinary, failures, successes, added passing)',
        ordinary='128 teacher + 96 replay + 32 fitting', failure='16 fitting + 16 replay, state stratified',
        additional_passing='Same action multiset and per-update source counts. Independent arm permutes passing indices across updates within source.',
        fixed_threshold=.5, stage1_gate='99% recall, at most 1% feasible false rejection on each fresh split; six old goal actions accepted',
        actor_updates=0,td_updates=0))
    all_results = {}
    for seed in SEEDS:
        seed_out = a.output/f'seed_{seed}'
        seed_out.mkdir()
        planner = new_probe(checkpoint,device,seed)
        identity = fingerprint(planner)
        del planner
        failure_pool = FailureAnchorPool(raw,data,device)
        for key in ('fit','replay'):
            np.testing.assert_array_equal(failure_pool.rows[key],pairs[f'{key}_failure_indices'])
        plan = batch_plan(seed,weights,groups,goal_pool,failure_pool,pairs['available'])
        assert all(c['eligible_rows']==c['sampled_rows'] for c in failure_pool.coverage().values())
        trace = seed_out/'batches.npz'
        np.savez_compressed(trace,**plan)
        use = plan['same_state']>=0
        p = plan['independent'][use]
        f = plan['failure'][use]
        state_keys = np.unique(pass_obs,axis=0,return_inverse=True)[1]
        schedule = dict(extra_passing_draws=int(use.sum()),empty_positive_batches=int((~use.any(axis=1)).sum()),
                        independent_same_state_fraction=float((state_keys[p]==state_keys[f]).mean()),
                        mean_extra_passing_per_update=float(use.sum()/UPDATES),digest=sha(trace))
        train = {k:torch.as_tensor(v,device=device) for k,v in plan.items()}
        seed_result = dict(schedule=schedule, initial_weights_digest=identity, arms={})
        for mode in MODES:
            out = seed_out/mode
            out.mkdir()
            model = new_probe(checkpoint,device,seed)
            assert fingerprint(model)==identity
            duration = fit_arm(model,train,data,failure_pool.tensors,positives,mode,seed,out)
            model.eval()
            splits,predictions = evaluate(model,data,raw,joint_masks,case_lookup)
            report = dict(splits=splits, gate=gate(splits),seconds=duration)
            dump(out/'results.json',report)
            torch.save(dict(state_dict=model.state_dict(),kind='immediate_rejection_diagnostic',seed=seed),out/'probe.pt')
            np.savez_compressed(out/'predictions.npz',**predictions)
            seed_result['arms'][mode] = report
        all_results[str(seed)] = seed_result
        dump(a.output/'results.json',all_results)
    assert all(sha(p)==h for p,h in frozen.items())
    passed = all(r['arms']['same_state']['gate']['passed'] for r in all_results.values())
    dump(a.output/'status.json',dict(phase='stage1_passed_pending_td' if passed else 'stopped_stage1_gate_failed',
        execution_completed=True,seeds_completed=len(SEEDS),stage1_passed=passed,actor_updates=0,td_updates=0))


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('artifacts','source','repair','success','geometry','coverage','pairs','output'):
        parser.add_argument('--'+name,type=Path,required=True)
    args = parser.parse_args()
    try:
        main(args)
    except BaseException as error:
        if args.output.exists():
            dump(args.output/'status.json',dict(phase='error',error=repr(error),actor_updates=0,td_updates=0))
        raise
