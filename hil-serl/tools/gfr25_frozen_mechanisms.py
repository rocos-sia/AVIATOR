"""Frozen CUDA Q, target, and hidden-layer gradient diagnostics. No updates."""
import json
from pathlib import Path
from itertools import combinations
import numpy as np
import jax
import jax.numpy as jnp
from flax import serialization
from tools.gfr21_native_hilserl_critic import ROOT,OUT as SOURCE,KEYS,create,predict,parameter_digest,digest
from tools.gfr22_native_critic_sampling_control import batch_of

RUN=ROOT/'outputs/gfr_native_critic_boundary_coverage_20261128'
OUT=ROOT/'outputs/gfr_boundary_critic_mechanism_audit_20261128'
LOGROOT=ROOT/'outputs/gfr_teacher_feedback_parallel_100k_gpu_20261128/teacher_run/seed_11/dynamic_teacher'
N=1024

def load(p):
    with np.load(p) as d:return {k:d[k] for k in d.files}
def write(p,x):p.write_text(json.dumps(x,indent=2)+'\n')
def stats(x):
    x=np.asarray(x).ravel()
    return dict(n=len(x),mean=float(x.mean()),std=float(x.std()),p05=float(np.quantile(x,.05)),p50=float(np.median(x)),p95=float(np.quantile(x,.95)))
def qstats(q,y=None):
    result={h:stats(a) for h,a in [('q1',q[0]),('q2',q[1]),('min',q.min(0))]}
    result['twin_abs_gap']=stats(abs(q[0]-q[1]));result['min_below_mean']=stats(abs(q[0]-q[1])/2)
    if y is not None:
        for h,a in [('q1',q[0]),('q2',q[1]),('min',q.min(0))]:
            result[h].update(signed_error=stats(a-y),absolute_error=stats(abs(a-y)),overestimate_fraction=float(np.mean(a>y)))
    return result

@jax.jit
def target_once(agent,batch,key):
    rng,next_key=jax.random.split(key)
    actions,_=agent._compute_next_actions(batch,next_key)
    qt=agent.forward_target_critic(batch['next_observations'],actions,rng=rng)
    return batch['rewards']+.97*batch['masks']*qt.min(0),qt,actions

@jax.jit
def gradient(agent,obs,actions,targets,weights):
    def loss(params):
        q=agent.forward_critic({'state':obs},actions,rng=None,grad_params=params,train=False)
        return jnp.sum(weights[None,:]*(q-targets[None,:])**2)/2
    return jax.value_and_grad(loss)(agent.state.params)

def pack(arr,weights):
    n=len(arr['actions']);assert n<=N
    padded={k:np.pad(v,[(0,N-n)]+[(0,0)]*(v.ndim-1)) for k,v in arr.items()}
    return batch_of(padded),jnp.asarray(np.pad(weights,(0,N-n))),n

def main():
    OUT.mkdir(exist_ok=True);assert not (OUT/'mechanisms.json').exists()
    assert all(d.platform=='gpu' for d in jax.devices())
    d=load(SOURCE/'dataset.npz');new=load(RUN/'augmentation.npz');later=load(RUN/'later_probe.npz')
    checkpoints=[RUN/f'seed_{s}'/a/f'state_{step:06d}.msgpack' for s in [2111,2112,2113] for a in ['old_data','boundary_augmented'] for step in [10000,12500,15000,20000]]
    sources=[SOURCE/'dataset.npz',RUN/'augmentation.npz',RUN/'later_probe.npz',LOGROOT/'worker_0.jsonl',Path(__file__).resolve(),*checkpoints]
    native=json.loads((SOURCE/'protocol.json').read_text());sources.extend(Path(p) for p in native['official_source_hashes'])
    hashes={str(p):digest(p.read_bytes()) for p in sources}
    assert all(hashes[p]==h for p,h in native['official_source_hashes'].items())
    terminal={}
    for split in ['fit','validation']:
        arr={k:np.concatenate([d[f'{split}_{p}_{k}'] for p in ['prior','online']]) for k in KEYS}
        for kind,mask in [('reject',arr['rewards'][:,0]<-9),('success',(arr['terminals'][:,0]==1)&(arr['rewards'][:,0]>0))]:
            ids=np.flatnonzero(mask);_,unique=np.unique(np.c_[arr['observations'][ids],arr['actions'][ids]],axis=0,return_index=True);ids=ids[np.sort(unique)]
            terminal[split+'_'+kind]={k:v[ids] for k,v in arr.items()}
    seen=np.array([c.split('/')[0] in ['train_01','train_03','train_05'] for c in later['cases']])
    terminal['later_seen_reject']={k:later[k][seen] for k in KEYS}
    # Match exact observations/actions to their recorded teacher intervention.
    key=lambda o,a:np.r_[np.asarray(o,np.float32),np.asarray(a,np.float32)].tobytes()
    wanted={key(o,a) for name in ['later_seen_reject','validation_reject'] for o,a in zip(terminal[name]['observations'],terminal[name]['actions'])}
    logmatches={}
    for line in (LOGROOT/'worker_0.jsonl').open():
        r=json.loads(line)
        if r['event']=='transition' and r['intervention']:
            k=key(r['observation'],r['proposal_action'])
            if k in wanted:logmatches[k]=r
    assert len(logmatches)==len(wanted)
    pairs={}
    for name in ['later_seen_reject','validation_reject']:
        arr=terminal[name];rr=[logmatches[key(o,a)] for o,a in zip(arr['observations'],arr['actions'])]
        assert all(r['intervention'] and not r['proposal_accepted'] for r in rr)
        pairs[name]=np.asarray([r['executed_action'] for r in rr],np.float32)
    # Frozen gradients use the same populations/strata as training. All rare
    # groups exact; large old nonterminal pools use fixed1024-row probes.
    groups={};rng=np.random.default_rng(2501)
    for p in ['prior','online']:
        r=d[f'fit_{p}_rewards'][:,0];t=d[f'fit_{p}_terminals'][:,0]
        for kind,mask in [('reject',r<-9),('success',(r>0)&(t==1)),('nonterminal',t==0)]:
            ids=np.flatnonzero(mask)
            if not len(ids):continue
            if len(ids)>N:ids=np.sort(rng.choice(ids,N,replace=False))
            groups[p+'_'+kind]=({k:d[f'fit_{p}_{k}'][ids] for k in KEYS},np.ones(len(ids))/len(ids))
    for kind,mask in [('reject',new['rewards'][:,0]<-9),('nonterminal',new['terminals'][:,0]==0)]:
        ids=np.flatnonzero(mask);b=new['buckets'][ids];buckets=sorted(set(b))
        w=np.array([1/len(buckets)/np.sum(b==x) for x in b])
        groups['new_'+kind]=({k:new[k][ids] for k in KEYS},w)
    for name in ['fit_success','validation_success']:
        arr=terminal[name];groups['audit_'+name]=(arr,np.ones(len(arr['actions']))/len(arr['actions']))
    # Near-end probes are reporting only, never included in training gradient.
    for p in ['prior','online']:
        ids=np.flatnonzero((d[f'fit_{p}_terminals'][:,0]==0)&(d[f'fit_{p}_observations'][:,39]>=.95))
        groups['near_end_'+p]=({k:d[f'fit_{p}_{k}'][ids] for k in KEYS},np.ones(len(ids))/len(ids))
    packed={k:pack(*v) for k,v in groups.items()}
    template=create();rows=[];prediction_arrays={};gradient_layout=None
    weights_by_arm={'old_data':{'prior_success':.125,'prior_nonterminal':.375,'online_success':.125,'online_reject':.25,'online_nonterminal':.125},
        'boundary_augmented':{'prior_success':.125,'prior_nonterminal':.375,'online_success':.125,'online_reject':.125,'online_nonterminal':.0625,'new_reject':.125,'new_nonterminal':.0625}}
    for seed in [2111,2112,2113]:
        for arm in ['old_data','boundary_augmented']:
            for step in [10000,12500,15000,20000]:
                agent=template.replace(state=serialization.from_bytes(template.state,(RUN/f'seed_{seed}'/arm/f'state_{step:06d}.msgpack').read_bytes()))
                before=parameter_digest(agent.state)
                row=dict(seed=seed,arm=arm,updates=step,q={},pairs={},targets={},gradients={})
                for name,arr in terminal.items():
                    q=predict(agent,arr['observations'],arr['actions']);row['q'][name]=qstats(q,arr['rewards'][:,0])
                    prediction_arrays[f'{seed}_{arm}_{step}_{name}']=q
                    if name in pairs:
                        qa=predict(agent,arr['observations'],pairs[name]);m=qa-q
                        row['pairs'][name]=dict(accepted=qstats(qa),margin={h:stats(v) for h,v in [('q1',m[0]),('q2',m[1]),('min',qa.min(0)-q.min(0))]},
                            min_margin_positive_fraction=float(np.mean(qa.min(0)>q.min(0))),
                            note='Teacher action directly accepted, generally nonterminal; positive margin is NOT a verified long-return ranking target.')
                        prediction_arrays[f'{seed}_{arm}_{step}_{name}_accepted']=qa
                gradients={}
                for name,(batch,w,n) in packed.items():
                    ts=[];tqs=[]
                    for noise in range(4):
                        yt,tq,na=target_once(agent,batch,jax.random.PRNGKey(25000+noise));ts.append(yt);tqs.append(tq)
                    targets=jnp.mean(jnp.stack(ts),axis=0);qt=np.asarray(jnp.stack(tqs))[:,:,:n]
                    tt=np.asarray(jnp.stack(ts))[:,:n];ww=np.asarray(w)[:n]
                    rewards=np.asarray(batch['rewards'])[:n];masks=np.asarray(batch['masks'])[:n]
                    assert np.all(tt[:,masks==0]==rewards[None,masks==0])
                    row['targets'][name]=dict(n=n,weighted_target_mean=float(np.sum(tt.mean(0)*ww)),
                        weighted_negative_fraction=float(np.sum((tt<0).mean(0)*ww)),
                        reward_mean=float(np.sum(rewards*ww)),
                        target_q_heads_mean=[float(np.sum(qt[:,h].mean(0)*ww)) for h in range(2)],
                        min_vs_mean_target_penalty=float(.97*np.sum((abs(qt[:,0]-qt[:,1])/2).mean(0)*masks*ww)),
                        target_twin_gap_mean=float(np.sum(abs(qt[:,0]-qt[:,1]).mean(0)*ww)),
                        terminal_targets_exact=True)
                    if step!=15000 and not name.startswith('near_end'):
                        loss,g=gradient(agent,batch['observations']['state'],batch['actions'],targets,w)
                        leaves=jax.tree_util.tree_flatten_with_path(g)[0]
                        hidden=[];readout=[]
                        if gradient_layout is None:gradient_layout=[dict(path=str(p),shape=list(x.shape)) for p,x in leaves if 'critic' in str(p)]
                        for path,x in leaves:
                            ps=str(path)
                            if 'critic' not in ps:continue
                            (hidden if 'VmapMLP_0' in ps else readout).append(x.ravel())
                        gradients[name]={'hidden':jnp.concatenate(hidden),'readout':jnp.concatenate(readout)}
                        row['gradients'][name]=dict(loss=float(loss),hidden_norm=float(jnp.linalg.norm(gradients[name]['hidden'])),readout_norm=float(jnp.linalg.norm(gradients[name]['readout'])))
                if gradients:
                    interactions={}
                    for layer in ['hidden','readout']:
                        gs={k:v[layer] for k,v in gradients.items()}
                        def cos(a,b):return float(jnp.vdot(a,b)/(jnp.linalg.norm(a)*jnp.linalg.norm(b)).clip(1e-30))
                        total=sum(weights_by_arm[arm][k]*gs[k] for k in weights_by_arm[arm])
                        # Both objectives evaluated at THIS same frozen checkpoint,
                        # isolating local effect of replacing the replay strata.
                        old=sum(weights_by_arm['old_data'][k]*gs[k] for k in weights_by_arm['old_data'])
                        augmented=sum(weights_by_arm['boundary_augmented'][k]*gs[k] for k in weights_by_arm['boundary_augmented'])
                        added=augmented-old;val=gs['audit_validation_success'];fit=gs['audit_fit_success']
                        pairs_cos={a+'__'+b:cos(gs[a],gs[b]) for a,b in combinations(['online_reject','new_reject','new_nonterminal','audit_fit_success','audit_validation_success'],2)}
                        interactions[layer]=dict(pair_cosines=pairs_cos,training_total_norm=float(jnp.linalg.norm(total)),
                            fit_success_vs_total_cos=cos(fit,total),validation_success_vs_total_cos=cos(val,total),
                            validation_success_vs_old_objective_cos=cos(val,old),validation_success_vs_augmented_objective_cos=cos(val,augmented),
                            validation_success_vs_replacement_delta_cos=cos(val,added),
                            validation_loss_plain_descent_derivative=-float(jnp.vdot(val,total)),
                            validation_loss_replacement_descent_derivative=-float(jnp.vdot(val,added)),
                            group_validation_descent_derivatives={k:-weights_by_arm[arm].get(k,0)*float(jnp.vdot(val,g)) for k,g in gs.items() if k in weights_by_arm[arm]})
                    row['gradient_interactions']=interactions
                assert parameter_digest(agent.state)==before
                rows.append(row);write(OUT/f'diagnostic_{seed}_{arm}_{step}.json',row)
                print(seed,arm,step,'frozen diagnostics complete',flush=True)
    # Differential shift versus action-specific margin change, paired by state.
    shifts={}
    for name in ['later_seen_reject','validation_reject']:
        rs=[]
        for seed in [2111,2112,2113]:
            pred=lambda arm,suffix='':prediction_arrays[f'{seed}_{arm}_20000_{name}{suffix}'].min(0)
            dr=pred('boundary_augmented')-pred('old_data');da=pred('boundary_augmented','_accepted')-pred('old_data','_accepted')
            common=(da+dr)/2;md=da-dr
            rs.append(dict(seed=seed,reject_shift=stats(dr),accepted_shift=stats(da),pair_common_shift=stats(common),margin_change=stats(md),
                both_actions_down_fraction=float(np.mean((da<0)&(dr<0))),margin_improved_fraction=float(np.mean(md>0)),
                paired_shift_correlation=float(np.corrcoef(da,dr)[0,1])))
        shifts[name]=rs
    assert hashes=={str(p):digest(p.read_bytes()) for p in sources}
    np.savez_compressed(OUT/'predictions.npz',**prediction_arrays)
    write(OUT/'mechanisms.json',dict(rows=rows,shifts=shifts,gradient_parameter_layout=gradient_layout,
        gradient_weights=weights_by_arm,hashes=hashes,source_hashes_unchanged=True,actor_updates=0,critic_updates=0,
        devices=[str(x) for x in jax.devices()],
        limits='No optimizer or parameter updates. Target means average4 fixed native policy-noise samples; large nonterminal populations use fixed1024-row samples. Gradients are local raw SGD derivatives, NOT historical Adam causality. Validation gradients used only for diagnostics. Same-state accepted actions lack independently verified long-return targets. Original heldout30 untouched.'))

if __name__=='__main__':main()
