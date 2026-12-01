"""Read-only replay/value audit of frozen GFR18/19 checkpoints; no optimizer steps."""
import hashlib
import json
from pathlib import Path

import numpy as np
import torch

from tools.gfr3_sac import Critic, GaussianActor, GAMMA

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT/'outputs/gfr_feedback_integrity_audit_20261128'
KEYS = ('observations', 'actions', 'rewards', 'next_observations', 'terminals')
ARMS = {
    'fixed_demo': ROOT/'outputs/gfr_teacher_feedback_scratch_100k_gpu_20261127/seed_11/fixed_demo',
    'dynamic_teacher': ROOT/'outputs/gfr_teacher_feedback_parallel_100k_gpu_20261128/teacher_run/seed_11/dynamic_teacher',
}


def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def stats(x):
    x = np.asarray(x).reshape(-1)
    if not len(x):
        return {'n': 0}
    return dict(n=len(x), mean=float(x.mean()), min=float(x.min()), max=float(x.max()),
                p05=float(np.quantile(x, .05)), p95=float(np.quantile(x, .95)))


def integrity(arr):
    o, a, r, n, t = arr
    r, t = r[:, 0], t[:, 0]
    reject = r < -9
    success = (t == 1) & ~reject
    accepted = ~reject
    expected = 10*(n[:, 39].astype(float)-o[:, 39])-.0001-.0001*np.sum((a.astype(float)-o[:, 33:35])**2, axis=1)
    expected += np.where(reject, -10., np.where(success, 1., 0.))
    return dict(rows=len(o), finite=all(bool(np.isfinite(v).all()) for v in arr),
        action_max_abs=float(np.abs(a).max()), terminal_values=np.unique(t).tolist(),
        reject_count=int(reject.sum()), success_count=int(success.sum()),
        reject_without_terminal=int(np.sum(reject & (t != 1))),
        accepted_history_max_error=float(np.abs(n[accepted, 33:35]-a[accepted]).max()),
        reject_q_progress_max_error=float(np.abs(n[reject][:, list(range(4,18))+[39]]-o[reject][:, list(range(4,18))+[39]]).max()) if reject.any() else 0.,
        success_progress_max_error=float(np.abs(n[success,39]-1).max()) if success.any() else 0.,
        rejected_successor_flag_errors=int(np.sum(n[reject,37] != 1)),
        accepted_successor_feedback_errors=int(np.count_nonzero(n[accepted,36:39])),
        before_feedback_nonzero=int(np.count_nonzero(o[:,36:39])),
        progress_decrease_count=int(np.sum(n[:,39] < o[:,39]-1e-7)),
        reward_reconstruction_error=stats(np.abs(r-expected)),
        reward_by_class={k:stats(r[m]) for k,m in [('reject',reject),('success',success),('nonterminal',t==0)]})


def branch_audit(arm, folder, step, prior, online):
    o,a,r,n,t = online
    reject = r[:,0] < -9
    shadows = np.flatnonzero(reject) if arm == 'dynamic_teacher' else np.array([], dtype=int)
    actual = np.flatnonzero(~reject) if arm == 'dynamic_teacher' else np.arange(len(o))
    assert len(actual) == step
    continuing = t[actual[:-1],0] == 0
    chain_error = np.abs(n[actual[:-1]][continuing]-o[actual[1:]][continuing]).max(initial=0)
    out = dict(actual_proposals=len(actual), shadow_count=len(shadows),
               nonterminal_chain_max_error=float(chain_error))
    if len(shadows):
        teacher = shadows-1
        out.update(shadow_predecessor_terminal_errors=int(np.sum(r[teacher,0] < -9)),
                   shadow_same_observation_max_error=float(np.abs(o[shadows]-o[teacher]).max()),
                   teacher_prior_tail_max_errors={k:float(np.abs(prior[i][-len(teacher):]-online[i][teacher]).max()) for i,k in enumerate(KEYS)})
    errors = {k:0. for k in ['observation','executed_action','reward','next_observation','terminal','shadow_action']}
    log_count = 0
    for line in (folder/'worker_0.jsonl').open():
        row = json.loads(line)
        if row['event'] != 'transition' or row['proposal'] > step:
            continue
        idx = actual[row['proposal']-1]
        for name, val in [('observation',o[idx]),('executed_action',a[idx]),('reward',r[idx,0]),('next_observation',n[idx]),('terminal',t[idx,0])]:
            errors[name] = max(errors[name], float(np.max(np.abs(np.asarray(row[name],dtype=np.float32)-val))))
        if row['intervention']:
            errors['shadow_action'] = max(errors['shadow_action'], float(np.max(np.abs(a[idx+1]-row['proposal_action']))))
            assert r[idx+1,0] < -9 and t[idx+1,0] == 1
        log_count += 1
    out.update(log_rows_checked=log_count, log_replay_max_errors=errors)
    return out, actual


def value_audit(checkpoint, datasets, online_actual):
    saved = torch.load(checkpoint, map_location='cuda', weights_only=True)
    actor = GaussianActor(np.zeros(128), np.ones(128)).cuda()
    actor.load_state_dict(saved['actor'])
    nets = {}
    for key in ['q1','q2','target1','target2']:
        nets[key] = Critic(np.zeros(128), np.ones(128)).cuda().eval()
        nets[key].load_state_dict(saved[key])
    actor.eval()
    rng = np.random.default_rng(20261128)
    torch.manual_seed(20261128)
    result = {'alpha':float(saved['log_alpha'].exp()), 'groups':{}}
    for source, arr in datasets.items():
        o,a,r,n,t = arr
        for kind, mask in [('nonterminal',t[:,0]==0),('reject',r[:,0]<-9),('success',(t[:,0]==1)&(r[:,0]>0))]:
            ids = np.flatnonzero(mask)
            if len(ids)>4096:
                ids = np.sort(rng.choice(ids,4096,replace=False))
            if not len(ids):
                continue
            collected = {k:[] for k in ['q','target','td_error','q_actor_minus_behavior','target_actor_minus_behavior','twin_gap','return_upper_bound','terminal_error']}
            for start in range(0,len(ids),512):
                ix = ids[start:start+512]
                x,u,y,nx,terminal = [torch.as_tensor(v[ix],device='cuda') for v in arr]
                with torch.no_grad():
                    q1,q2 = nets['q1'](x,u),nets['q2'](x,u)
                    q = torch.minimum(q1,q2)
                    future,_ = actor.sample(nx)
                    target = y+GAMMA*(1-terminal)*torch.minimum(nets['target1'](nx,future),nets['target2'](nx,future))
                    proposed,_ = actor.sample(x)
                    pa = torch.minimum(nets['q1'](x,proposed),nets['q2'](x,proposed))
                    ta = torch.minimum(nets['target1'](x,proposed),nets['target2'](x,proposed))
                    tb = torch.minimum(nets['target1'](x,u),nets['target2'](x,u))
                    if terminal.bool().any():
                        assert torch.equal(target[terminal.bool()],y[terminal.bool()])
                    vals = dict(q=q,target=target,td_error=q-target,q_actor_minus_behavior=pa-q,
                        target_actor_minus_behavior=ta-tb,twin_gap=(q1-q2).abs(),
                        return_upper_bound=11-10*x[:,39:40],terminal_error=q-y)
                    for k,v in vals.items():
                        collected[k].append(v.cpu().numpy())
            c = {k:np.concatenate(v) for k,v in collected.items()}
            result['groups'][source+'_'+kind] = dict(population=int(mask.sum()),
                **{k:stats(v) for k,v in c.items() if k!='terminal_error' or kind!='nonterminal'},
                q_above_physical_upper_fraction=float(np.mean(c['q']>c['return_upper_bound']+1e-4)),
                target_above_physical_upper_fraction=float(np.mean(c['target']>c['return_upper_bound']+1e-4)),
                terminal_mae=float(np.abs(c['terminal_error']).mean()) if kind!='nonterminal' else None)
    # Stored actual next action versus Actor-sampled next action at identical successors.
    arr = datasets['online']
    ids = np.flatnonzero(arr[4][online_actual[:-1],0] == 0)
    if len(ids)>4096:
        ids = rng.choice(ids,4096,replace=False)
    gaps=[]
    with torch.no_grad():
        for start in range(0,len(ids),512):
            ix=ids[start:start+512]
            nx=torch.as_tensor(arr[3][online_actual[ix]],device='cuda')
            behavior=torch.as_tensor(arr[1][online_actual[ix+1]],device='cuda')
            proposed,_=actor.sample(nx)
            qa=torch.minimum(nets['target1'](nx,proposed),nets['target2'](nx,proposed))
            qb=torch.minimum(nets['target1'](nx,behavior),nets['target2'](nx,behavior))
            gaps.append((qa-qb).cpu().numpy())
    result['next_actor_vs_recorded_behavior_target_gap']=stats(np.concatenate(gaps))
    return result


def main():
    OUT.mkdir(exist_ok=True)
    assert torch.cuda.is_available(), 'No CPU neural fallback'
    torch.set_num_threads(1)
    sources = [ROOT/'hil-serl/tools'/f for f in ['gfr18_teacher_feedback_100k.py','gfr19_parallel_feedback.py','gfr3_sac.py','gfr1_direct_only_env.py','gfr3_train_sac_demo.py']]
    before={str(p):sha(p) for p in sources}
    results=[]
    # Snapshot available files at audit start; do not read partially written checkpoints.
    work=[]
    for arm,folder in ARMS.items():
        for step in [20000,40000,60000,80000,100000]:
            replay=folder/f'replay_{step:06d}.npz'
            if replay.exists() and (folder/f'evaluation_{step:06d}').exists():
                work.append((arm,folder,step,replay))
    for arm,folder,step,replay in work:
        checkpoint=folder/f'sac_{step:06d}.pt'
        hashes={str(p):sha(p) for p in [checkpoint,replay]}
        with np.load(replay) as data:
            arrays={label:tuple(data[label+'_'+k] for k in KEYS) for label in ['prior','online']}
        branch,actual=branch_audit(arm,folder,step,arrays['prior'],arrays['online'])
        counts=[float(np.mean(v[4][:,0]==1)) for v in arrays.values()]
        row=dict(arm=arm,step=step,integrity={k:integrity(v) for k,v in arrays.items()},
            branches=branch,expected_terminals_per_batch=128*sum(counts),
            probability_batch_without_terminal=float(np.prod([(1-p)**128 for p in counts])),
            values=value_audit(checkpoint,arrays,actual),input_hashes=hashes)
        assert hashes=={str(p):sha(p) for p in [checkpoint,replay]}
        (OUT/f'{arm}_{step:06d}.json').write_text(json.dumps(row,indent=2)+'\n')
        results.append(row)
        print(json.dumps(dict(arm=arm,step=step,finished=True)),flush=True)
    assert before=={str(p):sha(p) for p in sources}
    report=dict(training_sources_unchanged=True,source_hashes=before,results=results,
        scope='Read-only integrity and frozen CUDA value evaluation. No training, no heldout usage. Q upper bound is reward-only undiscounted positive return; no physical safety guarantee.')
    (OUT/'report.json').write_text(json.dumps(report,indent=2)+'\n')


if __name__=='__main__':
    main()
