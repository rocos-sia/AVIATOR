"""Fixed experiment: compare absolute Monte Carlo supervision with added within-state differences."""
import copy
import json
from pathlib import Path

import numpy as np
import torch
from tools.gfr31_critic_return_probe import BASE, OUT, CASES, CHECKPOINT, DEMOS, ROOT, save, digest
from tools.gfr15_critic_alignment import FrozenSAC

def tensor(x):
    return torch.as_tensor(np.asarray(x),dtype=torch.float32,device='cuda')

def metrics(scores,runs,margins):
    r=np.array([[v['target'] for v in row] for row in runs])
    y=r.mean(1)
    success=np.array([[v['completed'] for v in row] for row in runs]).mean(1)
    pick=int(np.argmax(scores)); best=int(np.argmax(y)); margin=int(np.argmax(margins))
    delta=r[best]-r[pick]
    gain=float(delta.mean()); se=float(delta.std(ddof=1)/np.sqrt(len(delta)))
    return dict(chosen=pick,margin_choice=margin,best=best,regret=gain,paired_se=se,
        missed=bool(gain>=.5 and gain>2*se),gain_over_margin=float(y[pick]-y[margin]),
        completion=float(success[pick]),oracle_completion=float(success.max()),
        completion_at_margin=float(success[margin]),return_by_action=y.tolist(),
        completion_by_action=success.tolist(),min_q=list(map(float,scores)))

def terminal_rows(cases):
    path=ROOT/'outputs/gfr_native_hilserl_critic_qualification_20261128/dataset.npz'
    rows={}
    def add(obs,a,y):
        x=np.r_[obs,a].astype(np.float32)
        rows[x.tobytes()]=(x,float(y))
    with np.load(path) as z:
        for split in ['fit','validation']:
            for pool in ['prior','online']:
                k=f'{split}_{pool}_'
                use=np.isin(z[k+'cases'],cases)&(z[k+'terminals'].ravel()==1)
                for o,a,y in zip(z[k+'observations'][use],z[k+'actions'][use],z[k+'rewards'].ravel()[use]):add(o,a,y)
    for case in cases:
        with np.load(DEMOS/(case.replace('/','__')+'.npz')) as d:
            for i in np.flatnonzero(d['terminals'].ravel()==1):add(d['observations'][i],d['actions'][i],d['rewards'].ravel()[i])
    out={}
    for label in ('success','reject'):
        group=[(x,y) for x,y in rows.values() if (y>0)==(label=='success')]
        x=tensor([v[0] for v in group])
        out[label]=(x[:,:128],x[:,128:],tensor([v[1] for v in group]))
    return out

def legacy_probes():
    path=ROOT/'outputs/gfr_native_hilserl_critic_qualification_20261128/dataset.npz'
    result={}
    with np.load(path) as z:
        for label,positive in [('success',True),('reject',False)]:
            parts=[]
            for k in ('validation_online_','validation_prior_'):
                mask=(z[k+'terminals'].ravel()==1)&((z[k+'rewards'].ravel()>0)==positive)
                parts.append([z[k+v][mask] for v in ('observations','actions','rewards')])
            o,a,y=[np.concatenate(v) for v in zip(*parts)]
            _,ids=np.unique(np.c_[o,a],axis=0,return_index=True)
            result[label]=tuple(tensor(v[ids]) for v in (o,a,y))
        result['regression_reject']=tuple(tensor(z['regression_'+k]) for k in ('observations','actions','rewards'))
    return {k:(o,a,y.flatten()) for k,(o,a,y) in result.items()}

def terminal_metrics(net,groups):
    with torch.no_grad():
        scores={}
        for label,(o,a,y) in groups.items():
            q1,q2=net.q1(o,a).flatten(),net.q2(o,a).flatten()
            scores[label]={'n':len(y)}
            for k,q in [('q1',q1),('q2',q2),('min',torch.minimum(q1,q2))]:
                e=(q-y).abs()
                scores[label][k]=dict(mae=e.mean().item(),p95=torch.quantile(e,.95).item())
        return scores

def fit(old,jobs,runs,groups,weight):
    model=copy.deepcopy(old)
    params=list(model.q1.parameters())+list(model.q2.parameters())
    for p in params:p.requires_grad_(True)
    opt=torch.optim.Adam(params,lr=3e-4)
    opt.load_state_dict(copy.deepcopy(old.saved['critic_optimizer']))
    subset=[i for i,j in enumerate(jobs) if j['split']=='fit']
    o=tensor([jobs[i]['obs'] for i in subset])[:,None,:].expand(-1,4,-1)
    a=tensor([jobs[i]['actions'] for i in subset])
    y=tensor([[np.mean([r['target'] for r in g]) for g in runs[i]] for i in subset])
    for _ in range(3000):
        loss=0
        for head in (model.q1,model.q2):
            residual=head(o,a).squeeze(-1)-y
            loss=loss+residual.square().mean()+weight*(residual-residual.mean(1,keepdim=True)).square().mean()
            for to,ta,ty in groups.values():
                loss=loss+(head(to,ta).flatten()-ty).square().mean()
        opt.zero_grad(set_to_none=True)
        loss.backward()
        torch.nn.utils.clip_grad_norm_(params,10.)
        opt.step()
    assert torch.isfinite(loss) and all(torch.equal(v,old.saved['actor'][k]) for k,v in model.actor.state_dict().items())
    return model

def train_only():
    torch.set_num_threads(1)
    old=FrozenSAC(CHECKPOINT)
    original_hash=digest(CHECKPOINT)
    jobs=json.loads((OUT/'jobs.json').read_text())
    runs={i:json.loads((OUT/f'runs_{i:02}.json').read_text()) for i,j in enumerate(jobs) if j['split']=='fit'}
    fit_terminals=terminal_rows(CASES['fit'])
    save(OUT/'repair_protocol.json',dict(source=original_hash,fit_cases=CASES['fit'],updates=3000,
        optimizer='60k critic Adam, same original moments and lr, clip norm 10. Full balanced strata per update.',
        arms='both heads regress finite MC returns plus exact terminal success and rejection MSE. Second arm adds centered within-state residual MSE at weight 1.',
        acceptance='each head and minimum: terminal success MAE<=.25, reject MAE<=1 and p95<=2 including historical 94 rejects; improve mean trajectory-1 regret with no rise on train07 and resolve material focal miss.',
        note='train05 independently reproduced mismatch before repair; validation snapshots not used in either gradient update.'))
    for name,weight in [('mc_absolute',0.),('mc_absolute_and_contrast',1.)]:
        net=fit(old,jobs,runs,fit_terminals,weight)
        torch.save(dict(q1=net.q1.state_dict(),q2=net.q2.state_dict(),actor_source=str(CHECKPOINT),
                        source_sha256=original_hash,updates=3000),OUT/(name+'.pt'))
    assert old.unchanged() and digest(CHECKPOINT)==original_hash
    save(OUT/'trained.json',dict(actor_updates=0,critic_updates_per_arm=3000,hashes={p.name:digest(p) for p in OUT.glob('*.pt')}))

def main():
    torch.set_num_threads(1)
    proto=json.loads((OUT/'protocol.json').read_text())
    assert digest(CHECKPOINT)==proto['checkpoint']
    def load(name):return json.loads((OUT/name).read_text())
    jobs=load('jobs.json')
    runs=[load(f'runs_{i:02}.json') for i in range(len(jobs))]
    focus=load('focal.json')
    old=FrozenSAC(CHECKPOINT)
    fjob=json.loads((ROOT/'outputs/gfr_critic_repair_baseline_gpu_20261127/regression_train_02__traj_0000.json').read_text())
    fm=[r['score'] for r in json.loads((BASE/'train_02__traj_0000_candidates.json').read_text())['candidates']]
    fr=[[dict(target=r['soft_return'],completed=r['completed']) for r in g['runs']] for g in focus]
    def evaluate(net):
        scores=[]
        for j,rs in zip(jobs,runs):
            m=metrics(net.values(j['obs'],j['actions']).min(1),rs,j['margins'])
            q=net.values(j['obs'],j['actions'])
            mc=np.array(m['return_by_action'])
            scores.append(dict(case=j['case'],kind=j['kind'],split=j['split'],
                               head_mc_mae=[float(np.mean(abs(v-mc))) for v in (q[:,0],q[:,1],q.min(1))],
                               centered_min_mc_mae=float(np.mean(abs((q.min(1)-q.min(1).mean())-(mc-mc.mean())))),**m))
        focal=metrics(net.values(fjob['observation'],[g['action'] for g in focus]).min(1),fr,fm)
        qr=net.values(jobs[8]['obs'],jobs[8]['actions']).min(1)
        return dict(rows=scores,focal=focal,confirmation_q_difference=float(qr[2]-qr[0]))
    base=evaluate(old)
    # A validation-only recurrence is reported as exploratory; never use validation for fitting.
    recurring={k['case'] for k in base['rows'] if k['missed']}
    if base['focal']['missed']:recurring.add('train_02/traj_0000')
    cr=load('confirmation.json')
    cd=np.array([b['target']-a['target'] for a,b in zip(*cr)])
    confirmed=bool(cd.mean()>=.5 and cd.mean()>2*cd.std(ddof=1)/np.sqrt(len(cd)))
    primary_recurring=sorted(recurring)
    if confirmed:recurring.add('train_05/traj_0001')
    train=terminal_rows(CASES['fit'])
    val=terminal_rows(CASES['validation']+['train_04/traj_0001'])
    results=dict(original=base)
    legacy=legacy_probes()
    base['terminal_validation']=terminal_metrics(old,val)
    base['historical_probes']=terminal_metrics(old,legacy)
    if len(recurring)>=2:
        for name,w in [('mc_absolute',0.),('mc_absolute_and_contrast',1.)]:
            net=copy.deepcopy(old)
            path=OUT/(name+'.pt')
            assert digest(path)==load('trained.json')['hashes'][path.name]
            state=torch.load(path,map_location='cuda',weights_only=True)
            for k in ('q1','q2'):getattr(net,k).load_state_dict(state[k])
            report=evaluate(net)
            report['terminal_validation']=terminal_metrics(net,val)
            report['terminal_fit']=terminal_metrics(net,train)
            report['historical_probes']=terminal_metrics(net,legacy)
            for split in CASES:
                b=[r for r in base['rows'] if r['split']==split];new=[r for r in report['rows'] if r['split']==split]
                report[split+'_regret_delta']=float(np.mean([x['regret']-y['regret'] for x,y in zip(new,b)]))
            t=report['terminal_validation']
            terminal_pass=all(t['success'][k]['mae']<=.25 and t['reject'][k]['mae']<=1 and t['reject'][k]['p95']<=2 for k in ('q1','q2','min'))
            unselected=[r for r in report['rows'] if r['case']=='train_07/traj_0001']
            ref=[r for r in base['rows'] if r['case']=='train_07/traj_0001']
            report['independent_case_regret_delta']=float(np.mean([x['regret']-y['regret'] for x,y in zip(unselected,ref)]))
            report['terminal_pass']=terminal_pass
            hist=report['historical_probes']
            historical_pass=all(hist['success'][k]['mae']<=.25 and
                                all(hist[g][k]['mae']<=1 and hist[g][k]['p95']<=2 for g in ('reject','regression_reject'))
                                for k in ('q1','q2','min'))
            report['historical_pass']=historical_pass
            report['pass']=bool(terminal_pass and historical_pass and report['validation_regret_delta']<0 and report['independent_case_regret_delta']<=0 and not report['focal']['missed'])
            results[name]=report

    assert old.unchanged() and digest(CHECKPOINT)==proto['checkpoint']
    save(OUT/'results.json',dict(arms=results,recurring_cases=sorted(recurring),actor_updates=0,
        primary_cases=primary_recurring,confirmation=dict(passed=confirmed,delta=float(cd.mean()),se=float(cd.std(ddof=1)/np.sqrt(len(cd))),completions=[sum(v['completed'] for v in g) for g in cr]),repair_updates_per_arm=3000 if len(recurring)>=2 else 0))
if __name__=='__main__':
    import sys
    if sys.argv[1:]==['train']:train_only()
    else:main()
