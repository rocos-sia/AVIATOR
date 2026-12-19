"""Paired frozen-policy branches after two audited feasible first actions."""
import argparse
import gc
import json
import multiprocessing as mp
from pathlib import Path

import numpy as np
import torch

from tools.audit_static_collision import CollisionChecker
from tools.gfr1_remount_evaluate import dump, sha
from tools.gfr1_train_direct_only import install_guards
from tools.gfr2_teacher import make_env
from tools.gfr3_demo_transitions import unpack_state, pack_state
from tools.gfr3_sac import GAMMA, Critic
from tools.gfr4_common import require_memory_limit
from tools.gfr11_critic_repair import single_step
from tools.gfr14_diagnose_critic import load_models
from tools.gfr14_prepare_critic_data import read_npz
from tools.gfr17_joint_margin_data import records

SPLITS = ('fit','fresh_test','fresh_development')
HORIZON = 16
DRAWS = 4


def models(a):
    frozen = load_models(a.geometry)
    actor = frozen['local_geometry'].actor
    device = frozen['local_geometry'].device
    alpha = frozen['local_geometry'].alpha
    with torch.no_grad():
        checkpoint = torch.load(a.artifacts/'bc/sac_060000.pt',map_location=device,weights_only=True)
        for k,v in actor.state_dict().items():
            torch.testing.assert_close(v,checkpoint['actor'][k],rtol=0.,atol=0.)
        old_alpha = float(checkpoint['log_alpha'].exp())
        assert alpha==old_alpha
        originals = {}
        for k in ('q1','q2','target1','target2'):
            c = Critic(np.zeros(128),np.ones(128)).to(device)
            c.load_state_dict(checkpoint[k])
            originals[k] = c.eval().requires_grad_(False)
    return actor, alpha, dict(original_60k=originals, **{
        k:{n:getattr(v,n) for n in ('q1','q2','target1','target2')} for k,v in frozen.items()}), device


def state_jobs(a):
    paths = {s:a.joint/'data'/f'{s}.npz' for s in SPLITS}
    data = {s:read_npz(p) for s,p in paths.items()}
    meta = {'fit':json.loads((a.repair/'data/fit_groups.json').read_text()),
        'fresh_test':[g for g in json.loads((a.coverage/'data/groups.json').read_text()) if g['split']=='fresh_test'],
        'fresh_development':json.loads((a.repair/'data/development_groups.json').read_text())}
    with np.load(a.geometry/'geometry_cache.npz') as cache:
        geom_cache = {o.tobytes():i for i,o in enumerate(cache['observations'])}
        coefficients = cache['coefficients']
    selection = {}
    snapshots = {}
    for split in SPLITS:
        d = data[split]
        for g in meta[split]:
            ix = np.flatnonzero(d['group']==g['id'])
            feasible = ix[d['accepted'][ix] & (d['terminals'][ix]==0)]
            if len(feasible)<2 or d['accepted'][ix].all():
                continue
            case = g['case']
            snap_key = (split,case)
            if snap_key not in snapshots:
                file = case.replace('/','__')+'.npz'
                if split=='fresh_development':
                    path = a.repair/'baseline'/file
                elif split=='fit' and (a.artifacts/'demonstrations'/file).is_file():
                    path = a.artifacts/'demonstrations'/file
                else:
                    path = a.coverage/'teacher'/file
                snapshots[snap_key] = read_npz(path,('states',))['states']
                paths[str(path)] = path
            obs = d['observations'][feasible[0]]
            assert np.all(d['observations'][feasible]==obs)
            # Deduplicate actions before preserving the original row order.
            _,unique_ids = np.unique(d['actions'][feasible],axis=0,return_index=True)
            feasible = feasible[np.sort(unique_ids)]
            if len(feasible)<2:
                continue
            selection.setdefault(case,[]).append(dict(split=split,case=case,group=g['id'],frame=g['frame'],
                state=snapshots[snap_key][g['frame']],obs=obs,
                geom=coefficients[geom_cache[obs.tobytes()]], actions=d['actions'][feasible],
                joint_coefficients=d['linear'][feasible[0]]))
    return selection,list(paths.values())


def min_joint(spec, action):
    return float(np.min(spec['joint_coefficients'][:,0]+spec['joint_coefficients'][:,1:]@action))


def estimates(qs, x, a):
    result = {}
    with torch.no_grad():
        for name, net in qs.items():
            inp = x[:,:128] if name=='original_60k' else x
            q1,q2=(float(net[k](inp,a).item()) for k in ('q1','q2'))
            target1,target2=(float(net[k](inp,a).item()) for k in ('target1','target2'))
            result[name] = dict(q1=q1,q2=q2,min_q=min(q1,q2),min_target=min(target1,target2))
    return result


def rollout(env, audit, actor, device, alpha, first_reward, state, next_obs, seed):
    unpack_state(env,state)
    torch.manual_seed(seed)
    reward = [float(first_reward)]
    entropy = [0.]
    termination = None
    for _ in range(1,HORIZON):
        with torch.no_grad():
            action, logp = actor.sample(torch.as_tensor(next_obs,device=device)[None])
        next_obs, r, done, info, accepted = single_step(env,audit,action[0].cpu().numpy())
        reward.append(float(r))
        entropy.append(float(-alpha*logp.item()))
        if done:
            termination = 'goal' if accepted and info['termination']=='end' else 'rejected'
            if accepted:
                assert termination=='goal'
            break
    discount = GAMMA**np.arange(len(reward))
    discounted = float(discount @ (np.asarray(reward)+np.asarray(entropy)))
    return dict(steps=len(reward), outcome=termination or 'horizon_survived',
        sampled_soft_return=discounted if termination else None, partial_soft_return=discounted,
        rewards=reward, entropy_terms=entropy)


def worker(params):
    a,record,specs = params
    install_guards()
    actor,alpha,qs,device = models(a)
    env = make_env(record)
    audit = CollisionChecker(record['true_model'])
    results = []
    try:
        for spec in specs:
            obs = unpack_state(env,spec['state'])
            np.testing.assert_allclose(obs,spec['obs'],atol=1e-5,rtol=0.)
            x = torch.as_tensor(np.r_[spec['obs'],spec['geom']],device=device)[None]
            with torch.no_grad():
                mean,_ = actor.sample(x[:,:128],True)
            actions = spec['actions']
            distances = np.linalg.norm(actions-mean[0].cpu().numpy(),axis=1)
            first = int(distances.argmin())
            rest = sorted((i for i in range(len(actions)) if i!=first),
                key=lambda i:(-min_joint(spec,actions[i]),distances[i],i))
            chosen = (first,rest[0])
            candidates = []
            for i in chosen:
                action = actions[i]
                unpack_state(env,spec['state'])
                nxt,r,done,info,passed = single_step(env,audit,action)
                assert passed and not done
                after = pack_state(env)
                pred = estimates(qs,x,torch.as_tensor(action,device=device)[None])
                data = dict(action=action.tolist(),distance_to_actor=float(distances[i]),
                    joint_linear_rad=min_joint(spec,action),
                    joint_exact_rad=env._last_direct_candidate['joint_limit_margin_rad'],
                    estimates=pred,draws=[])
                # Common randomness across both actions of the same state.
                # The split offsets also keep the seed families disjoint.
                base = 100000*(SPLITS.index(spec['split'])+1)+100*spec['group']
                for draw in range(DRAWS):
                    data['draws'].append(rollout(env,audit,actor,device,alpha,r,after,nxt,base+draw))
                candidates.append(data)
            results.append(dict(**{k:spec[k] for k in ('split','case','group','frame')},
                available_candidates=len(actions),branches=candidates))
        return results
    finally:
        env.close()
        del env,audit
        gc.collect()


def evaluate(groups):
    totals = {}
    for s in SPLITS:
        states = [g for g in groups if g['split']==s]
        outcome = {}
        for b,name in enumerate(('nearest_actor','best_joint_alternative')):
            samples = [d for g in states for d in g['branches'][b]['draws']]
            outcome[name] = {o:sum(d['outcome']==o for d in samples)
                for o in ('rejected','goal','horizon_survived')}
        states_with_discordance = 0
        paired = []
        for g in states:
            a,b = g['branches']
            discordant = False
            for k,(first,second) in enumerate(zip(a['draws'],b['draws'])):
                if (first['outcome']=='rejected') != (second['outcome']=='rejected'):
                    discordant = True
                    paired.append(dict(g=g,k=k,better=int(first['outcome']=='rejected')))
            states_with_discordance += discordant
        estimates_summary = {}
        for mode in ('original_60k','zero_geometry','local_geometry','linear_joint'):
            wins=[]; exact=[]; terminal_error=[]; terminal_bias=[]; positive_fail=[]
            for p in paired:
                a,b = p['g']['branches']
                q = ([a['joint_linear_rad'],b['joint_linear_rad']] if mode=='linear_joint' else
                     [x['estimates'][mode]['min_q'] for x in (a,b)])
                wins.append(.5 if q[0]==q[1] else int(q[1]>q[0])==p['better'])
            if mode!='linear_joint':
                for g in states:
                    a,b = g['branches']
                    q = [x['estimates'][mode]['min_q'] for x in (a,b)]
                    for first,second in zip(a['draws'],b['draws']):
                        x,y = first['sampled_soft_return'],second['sampled_soft_return']
                        for estimate,branch in zip(q,(first,second)):
                            actual = branch['sampled_soft_return']
                            if actual is None:
                                continue
                            terminal_error.append(abs(estimate-actual))
                            terminal_bias.append(estimate-actual)
                            if branch['outcome']=='rejected':
                                positive_fail.append(estimate>0)
                        if x is not None and y is not None and abs(x-y)>1e-6:
                            exact.append(.5 if q[0]==q[1] else (q[1]>q[0])==(y>x))
            estimates_summary[mode] = dict(discordant_pair_accuracy=float(np.mean(wins)) if wins else None,
                both_terminal_pairs=len(exact), terminal_return_pair_accuracy=float(np.mean(exact)) if exact else None,
                terminal_samples=len(terminal_error),
                terminal_sample_mae=float(np.mean(terminal_error)) if terminal_error else None,
                mean_terminal_error=float(np.mean(terminal_bias)) if terminal_bias else None,
                positive_q_rejected=int(sum(positive_fail)),short_rejections_scored=len(positive_fail))
        totals[s] = dict(states=len(states),outcomes=outcome,discordant_pairs=len(paired),
            states_with_discordance=states_with_discordance,models=estimates_summary)
    return totals


def main(a):
    require_memory_limit()
    a.output.mkdir(parents=True,exist_ok=False)
    selections, dependencies = state_jobs(a)
    provenance = records(a)
    dependencies += [a.artifacts/'bc/sac_060000.pt',a.geometry/'zero_geometry/critic_final.pt',
        a.geometry/'local_geometry/critic_final.pt', a.geometry/'geometry_cache.npz', Path(__file__),
        a.repair/'data/fit_groups.json',a.repair/'data/development_groups.json',a.coverage/'data/groups.json',
        a.source/'dataset/train.json',a.source/'dataset/development.json',a.coverage/'new_records.json']
    hashes = {str(p):sha(p) for p in dependencies}
    selected = sum(len(g) for g in selections.values())
    dump(a.output/'protocol.json',dict(horizon=HORIZON,draws_per_action=DRAWS,starts=selected,
        selection='Mixed audited states with two distinct acceptable nonterminal actions',
        first_actions=['nearest to deterministic 60k Actor','largest linear joint margin among the other accepted actions'],
        subsequent_actions='Frozen stochastic 60k Actor with common seeds within state',
        soft_returns='Terminal branches only. Discount includes entropy at steps after fixed first action.',
        censored='Horizon-survived branches have partial sums only; used in 16-step risk comparison',
        limitations='Boundary-enriched repeated states; frozen-policy diagnostic; no retrospective threshold selection',
        actor_updates=0,td_updates=0,frozen_inputs=hashes))
    rows = []
    with mp.get_context('spawn').Pool(a.workers,maxtasksperchild=1) as pool:
        jobs = ((a,provenance[case],g) for case,g in selections.items())
        for result in pool.imap_unordered(worker,jobs,chunksize=1):
            rows.extend(result)
            row = dict(phase='branch_rollouts',states_finished=len(rows),states_planned=selected)
            dump(a.output/'status.json',row)
            print(json.dumps(row),flush=True)
    assert len(rows)==selected
    assert all(sha(p)==h for p,h in hashes.items())
    rows.sort(key=lambda x:(x['split'],x['group']))
    dump(a.output/'branches.json',rows)
    dump(a.output/'summary.json',evaluate(rows))
    dump(a.output/'status.json',dict(phase='completed',execution_completed=True,states=selected,
        branches=selected*2*DRAWS,actor_updates=0,td_updates=0))


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('source','coverage','geometry','joint','repair','artifacts','output'):
        parser.add_argument('--'+name,type=Path,required=True)
    parser.add_argument('--workers',type=int,default=3)
    args = parser.parse_args()
    try:
        main(args)
    except BaseException as error:
        if args.output.exists():
            dump(args.output/'status.json',dict(phase='error',execution_completed=False,error=repr(error)))
        raise
