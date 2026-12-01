"""Frozen CUDA inference, per-installation calibration and replay coverage audit.

No optimizer calls, feature replacements, new targets or validation fitting.
Nearest-neighbour distances use existing physically scaled input coordinates;
they are descriptive diagnostics, not a calibrated OOD or causality test.
"""
import json
from pathlib import Path
import numpy as np
from scipy.spatial.distance import cdist
from scipy.stats import spearmanr
import jax
from flax import serialization
from tools.gfr21_native_hilserl_critic import ROOT,OUT as SOURCE,create,predict,parameter_digest,digest

OUT=ROOT/'outputs/gfr_native_critic_validation_diagnosis_20261128'
CONTROL=ROOT/'outputs/gfr_native_critic_sampling_control_20261128'
SEEDS=(2111,2112,2113)
BLOCKS={'state':list(range(40)),'installation':list(range(40,64)),
        'null_basis':list(range(64,92)),'reference_preview':list(range(92,100)),
        'joint_margins':list(range(100,128)),'action':[128,129]}

def summary(q,y):
    result={'n':len(y)}
    if not len(y):return result
    for label,v in [('q1',q[:,0]),('q2',q[:,1]),('min',q.min(1))]:
        err=v-y[None]
        result[label]=dict(mae=float(np.abs(err).mean()),seed_mae=np.abs(err).mean(1).tolist(),
            signed_error=float(err.mean()),prediction_mean=float(v.mean()),target_mean=float(y.mean()),
            seed_p95_abs=np.quantile(np.abs(err),.95,axis=1).tolist(),
            fraction_abs_error_gt1=float((np.abs(err)>1).mean()))
    return result

def main():
    OUT.mkdir(exist_ok=True);assert not (OUT/'values.json').exists()
    assert all(d.platform=='gpu' for d in jax.devices())
    paths=[SOURCE/'dataset.npz',SOURCE/'candidate_states.json',SOURCE/'critic_stage1_state.msgpack']
    paths += [CONTROL/f'seed_{s}'/a/'state_010000.msgpack' for s in SEEDS for a in ['A_uniform','B_terminal_stratified']]
    hashes={str(p):digest(p.read_bytes()) for p in paths}
    with np.load(SOURCE/'dataset.npz') as d:data={k:d[k] for k in d.files}
    meta=[];xs=[];ys=[];population={}
    candidates=json.loads((SOURCE/'candidate_states.json').read_text())
    key=lambda o,a:np.r_[np.asarray(o,np.float32),np.asarray(a,np.float32)].tobytes()
    index={key(r['observation'],r['proposal_action']):r for r in candidates}
    all_fit=[]
    for split in ['fit','validation']:
        arr={k:np.concatenate([data[f'{split}_{p}_{k}'] for p in ['prior','online']])
            for k in ['observations','actions','rewards','terminals','cases']}
        xx=np.c_[arr['observations'],arr['actions']]
        if split=='fit':all_fit=xx
        for case in sorted(set(arr['cases'])):
            m=arr['cases']==case;r=arr['rewards'][:,0];t=arr['terminals'][:,0]
            population[case]=dict(split=split,replay_rows=int(m.sum()),reject_rows=int((m&(r<-9)).sum()),
                success_rows=int((m&(r>0)&(t==1)).sum()),nonterminal_rows=int((m&(t==0)).sum()))
        for kind,mask in [('reject',arr['rewards'][:,0]<-9),('success',(arr['terminals'][:,0]==1)&(arr['rewards'][:,0]>0))]:
            ids=np.flatnonzero(mask);_,unique=np.unique(xx[ids],axis=0,return_index=True);ids=ids[np.sort(unique)]
            for i in ids:
                row=dict(split=split,kind=kind,case=str(arr['cases'][i]),progress=float(xx[i,39]),
                    target=float(arr['rewards'][i,0]))
                if kind=='reject':
                    source=index[key(xx[i,:128],xx[i,128:])]
                    row.update(proposal=source['proposal'],teacher_action=source['executed_action'])
                meta.append(row);xs.append(xx[i]);ys.append(row['target'])
    x=np.asarray(xs,np.float32);y=np.asarray(ys,np.float32)
    template=create();qvalues={}
    for arm in ['A_uniform','B_terminal_stratified']:
        predictions=[]
        for seed in SEEDS:
            path=CONTROL/f'seed_{seed}'/arm/'state_010000.msgpack'
            agent=template.replace(state=serialization.from_bytes(template.state,path.read_bytes()))
            before=parameter_digest(agent.state.params)
            predictions.append(predict(agent,x[:,:128],x[:,128:]))
            assert parameter_digest(agent.state.params)==before
        qvalues[arm]=np.stack(predictions)
    agent=template.replace(state=serialization.from_bytes(template.state,(SOURCE/'critic_stage1_state.msgpack').read_bytes()))
    qvalues['baseline3000']=predict(agent,x[:,:128],x[:,128:])[None]
    groups={}
    for split in ['fit','validation']:
        for kind in ['reject','success']:
            ids=np.array([i for i,m in enumerate(meta) if m['split']==split and m['kind']==kind])
            for case in ['ALL']+sorted({meta[i]['case'].split('/')[0] for i in ids}):
                selected=ids if case=='ALL' else np.array([i for i in ids if meta[i]['case'].split('/')[0]==case])
                groups[f'{split}/{kind}/{case}']={a:summary(q[:,:,selected],y[selected]) for a,q in qvalues.items()}
    # Coverage against training terminals of the same class, then any replay.
    coverage={}
    for kind in ['reject','success']:
        fit=np.array([i for i,m in enumerate(meta) if m['split']=='fit' and m['kind']==kind])
        val=np.array([i for i,m in enumerate(meta) if m['split']=='validation' and m['kind']==kind])
        d=cdist(x[val],x[fit]);nearest=d.argmin(1)
        within=cdist(x[fit],x[fit]);np.fill_diagonal(within,np.inf)
        # Exact state observations with disagreeing terminal labels would be a
        # data/input inconsistency. Nonterminal returns are not exact targets.
        for j,i in enumerate(val):
            f=fit[nearest[j]]
            meta[i]['nearest_same_kind_fit']=dict(case=meta[f]['case'],row=int(f),distance=float(d[j,nearest[j]]),
                block_l2={b:float(np.linalg.norm(x[i,ix]-x[f,ix])) for b,ix in BLOCKS.items()})
        for start in range(0,len(val),64):
            vi=val[start:start+64];dd=cdist(x[vi],all_fit);near=dd.argmin(1)
            for j,i in enumerate(vi):meta[i]['nearest_any_fit_distance']=float(dd[j,near[j]])
        error=np.abs(qvalues['B_terminal_stratified'].min(1)[:,val]-y[val]).mean(0)
        coverage[kind]=dict(fit_terminal_n=len(fit),validation_terminal_n=len(val),
            fit_leave_one_row_out_distance_median=float(np.median(within.min(1))),
            validation_to_fit_distance_median=float(np.median(d.min(1))),
            validation_distance_error_spearman=float(spearmanr(d.min(1),error).statistic),
            caveat='Raw physical scaling, temporal correlations, small installation count. Not proof of causal OOD.')
    # Per-feature training support, using ALL replay, not just terminals.
    fitlo=all_fit.min(0);fithi=all_fit.max(0)
    support={}
    for split in ['fit','validation']:
        ids=np.array([i for i,m in enumerate(meta) if m['split']==split])
        outside=(x[ids]<fitlo-1e-6)|(x[ids]>fithi+1e-6)
        support[split]={b:dict(any_outside_fraction=float(outside[:,ix].any(1).mean()),
            dimensions_with_exceedance=[int(ix[j]) for j in np.flatnonzero(outside[:,ix].any(0))]) for b,ix in BLOCKS.items()}
    for i,m in enumerate(meta):
        m['observation']=x[i,:128].tolist();m['action']=x[i,128:].tolist()
        m['predictions']={a:q[:,:,i].tolist() for a,q in qvalues.items()}
    assert hashes=={str(p):digest(p.read_bytes()) for p in paths}
    out=dict(actor_updates=0,critic_updates=0,devices=[str(d) for d in jax.devices()],source_hashes_unchanged=True,
        hashes=hashes,rows=meta,groups=groups,population=population,coverage=coverage,feature_support=support,
        note='All predictions frozen; no input intervention or training. Validation names train_00/02/04 reflect original dataset names, not Critic fitting.')
    (OUT/'values.json').write_text(json.dumps(out,indent=2)+'\n')
    print(json.dumps(dict(groups=groups,coverage=coverage)),flush=True)

if __name__=='__main__':main()
