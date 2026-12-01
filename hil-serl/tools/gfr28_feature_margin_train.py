"""Independent geometry-feature vs margin-loss ablation, frozen Actor."""
import json
import time
from pathlib import Path
import numpy as np
import jax
import jax.numpy as jnp
from flax import serialization
from flax.core import freeze
from tools.gfr21_native_hilserl_critic import ROOT,OUT as SOURCE,KEYS,create as native_create,predict as native_predict,terminal_gate,parameter_digest,digest
from tools.gfr24_boundary_control import frozen,load,write
from tools.gfr28_critic_adapters import create,adapt_state,batch_of,predict,calibration

OUT=ROOT/'outputs/gfr_critic_feature_margin_ablation_20261128'
PREV=ROOT/'outputs/gfr_critic_success_factorial_20261128'
BOUND=ROOT/'outputs/gfr_native_critic_boundary_coverage_20261128'
BAL=ROOT/'outputs/gfr_critic_local_pair_balance_20261128'
START=ROOT/'outputs/gfr_native_critic_sampling_control_20261128'
SEEDS=(2111,2112,2113);STEPS=(10000,12500,15000,20000)
ARMS={'control':(False,False),'features_only':(True,False),'margin_only':(False,True)}
PAIR_INDICES=[383,403,384,404]

@jax.jit
def terminal_gradient(agent,o,c,a,y):
    def loss(params):
        q=agent.forward_critic(freeze({'state':o,'boundary':c}),a,rng=None,grad_params=params,train=False)
        return jnp.mean((q-y[None])**2)
    return jax.value_and_grad(loss)(agent.state.params)

def main():
    assert not (OUT/'training_protocol.json').exists()
    assert all(d.platform=='gpu' for d in jax.devices())
    fr=json.loads((OUT/'feature_report.json').read_text());assert fr['passed']
    bank=load(OUT/'features.npz');coeff=bank['coefficients'];lookup={o.tobytes():i for i,o in enumerate(bank['observations'])}
    feature_lookup=lambda obs:coeff[np.array([o.tobytes() in lookup and lookup[o.tobytes()] for o in obs],np.int64)]
    # No fallback for unknown observations; all queried observations frozen in bank.
    def get_features(obs):return coeff[np.array([lookup[o.tobytes()] for o in obs])]
    data=load(SOURCE/'dataset.npz');new=load(BOUND/'augmentation.npz');success=load(PREV/'success_coverage.npz')
    later=load(BOUND/'later_probe.npz');ls=load(PREV/'later_success_probe.npz')
    def attach(arr,source,pre=''):
        out={k:arr[pre+k] for k in KEYS};out['boundary']=coeff[bank[source+'__'+pre+'observations']]
        out['next_boundary']=coeff[bank[source+'__'+pre+'next_observations']];out['pair_role']=np.zeros(len(out['actions']),np.int32)
        for i,role in zip(PAIR_INDICES,[1,2,-1,-2]):
            mask=np.all(out['observations']==new['observations'][i],axis=1)&np.all(out['actions']==new['actions'][i],axis=1)
            out['pair_role'][mask]=role
        return out
    fit={p:attach(data,'data','fit_'+p+'_') for p in ['prior','online']}
    na=attach(new,'new');sa=attach(success,'success');allkeys=tuple(fit['prior'])
    native=json.loads((SOURCE/'protocol.json').read_text())
    paths=[START/f'seed_{s}/B_terminal_stratified/state_010000.msgpack' for s in SEEDS]
    files=[Path(__file__).resolve(),ROOT/'hil-serl/tools/gfr28_critic_adapters.py',OUT/'features.npz',OUT/'feature_report.json',
        SOURCE/'dataset.npz',BOUND/'augmentation.npz',BOUND/'later_probe.npz',PREV/'success_coverage.npz',PREV/'later_success_probe.npz',
        *paths,*[BAL/f'schedule_{s}.npz' for s in SEEDS],*map(Path,native['official_source_hashes'])]
    hashes={str(p):digest(p.read_bytes()) for p in files};assert all(hashes[p]==h for p,h in native['official_source_hashes'].items())
    templates={a:create(*flags) for a,flags in ARMS.items()};ntemplate=native_create()
    # Initial predictions, Actor, target weights and existing Adam history retained.
    old=ntemplate.replace(state=serialization.from_bytes(ntemplate.state,paths[0].read_bytes()))
    sample=na['observations'][PAIR_INDICES];sample_a=na['actions'][PAIR_INDICES]
    original_q=native_predict(old,sample,sample_a);initial_differences={}
    for arm,t in templates.items():
        a=adapt_state(old,t);assert frozen(a)==frozen(old)
        q=predict(a,sample,get_features(sample),sample_a);np.testing.assert_allclose(q,original_q,atol=2e-5,rtol=2e-5)
        initial_differences[arm]=float(np.max(abs(q-original_q)))
    # Verify custom zero-loss branch equals native TD loss on the same batch/noise.
    ids=np.tile(PAIR_INDICES,64);smoke={k:v[ids] for k,v in na.items()};b=batch_of(smoke)
    from tools.gfr22_native_critic_sampling_control import batch_of as native_batch
    oldloss,_=old.critic_loss_fn(native_batch(smoke),old.state.params,jax.random.PRNGKey(28))
    a=adapt_state(old,templates['control']);loss,_=a.critic_loss_fn(b,a.state.params,jax.random.PRNGKey(28));np.testing.assert_allclose(loss,oldloss,atol=2e-5,rtol=2e-5)
    a=adapt_state(old,templates['margin_only']);loss,mi=a.critic_loss_fn(b,a.state.params,jax.random.PRNGKey(28))
    np.testing.assert_allclose(loss,oldloss+.1*mi['margin_loss'],atol=2e-5,rtol=2e-5)
    write(OUT/'smoke.json',dict(initial_q_max_abs_differences=initial_differences,zero_adapter_matches_native_td=True,margin_additive_identity=True,actor_updates=0))
    proto=dict(arms=ARMS,actor_frozen=True,actor_updates=0,temperature_updates=0,seeds=SEEDS,initial='same B10000 incl target/Adam/rng',additional_updates=10000,endpoint=20000,checks=STEPS,
        common_sampling='GFR27 balanced_same_batch exact cached schedules. Same current/next observations, actions, rewards, class counts and JAX noise in all3 arms.',
        architecture='All3 arms256x256TanhLayerNorm; Critic input130+3, first-kernel extra3rows and matching Adam/target rows zero initialized. Control/margin extra3inputs identicallyzero; feature arm fills3physical margins. Actor unchanged128D.',
        parameter_change='1536 extra first-layer weights across twin MLPs relativeoriginal; SAME allocated parameter count in all3 arms. No hidden-layer widening.',
        feature_definition=fr['definition'],feature_scales=fr['input_features'],feature_caveat=fr['limits'],
        margin_definition='TD-MSE +0.1*mean_heads_activepairs(((Qpos-Qneg)-(Rpos-Rneg))^2). Only exact terminal pairs co-occurring in currentbatch. No added examples; no hinge sign-only loss; no new targets on nonterminal actions.',
        no_combined_arm=True,unmodified_upstream=True,local_gate='both pairs EACH head/min: successabs<=.25,rejectabs<=1,marginabs<=1',global_gate='original terminal_gate unchanged',
        no_harm='each watched group minMAE increase<=.1 in every seed vsnewcontrol; report small probes separately',heldout30_used=False,hashes=hashes,devices=[str(d) for d in jax.devices()])
    write(OUT/'training_protocol.json',proto)
    seen=lambda cs:np.array([c.split('/')[0] in ['train_01','train_03','train_05'] for c in cs])
    def cal(agent,arr,mask):return calibration(agent,arr['observations'][mask],get_features(arr['observations'][mask]),arr['actions'][mask],arr['rewards'][mask,0])
    def assess(agent,step):
        original={}
        for split in ['fit','validation']:
            arr={k:np.concatenate([data[f'{split}_{p}_{k}'] for p in ['prior','online']]) for k in KEYS}
            for kind,mask in [('reject',arr['rewards'][:,0]<-9),('success',(arr['terminals'][:,0]==1)&(arr['rewards'][:,0]>0))]:
                ids=np.flatnonzero(mask);_,ix=np.unique(np.c_[arr['observations'][ids],arr['actions'][ids]],axis=0,return_index=True);ids=ids[np.sort(ix)]
                original[split+'_'+kind]=cal(agent,arr,ids)
        original['regression_reject']=calibration(agent,data['regression_observations'],get_features(data['regression_observations']),data['regression_actions'],data['regression_rewards'])
        extra={'success_coverage':cal(agent,success,np.ones(len(success['actions']),bool)),
            'new_reject':cal(agent,new,new['rewards'][:,0]<-9)}
        for name,arr in [('later_reject',later),('later_success',ls)]:
            for sub,mask in [('seen',seen(arr['cases'])),('unseen',~seen(arr['cases']))]:extra[name+'_'+sub]=cal(agent,arr,mask)
        q=predict(agent,sample,get_features(sample),sample_a);pair_rows=[]
        for k,(pi,ni) in enumerate([(383,384),(403,404)]):
            qp=q[:,k];qn=q[:,k+2];yp=float(new['rewards'][pi,0]);yn=float(new['rewards'][ni,0]);heads={}
            for h,vp,vn in [('q1',qp[0],qn[0]),('q2',qp[1],qn[1]),('min',qp.min(),qn.min())]:
                heads[h]=dict(positive=float(vp),negative=float(vn),positive_abs_error=float(abs(vp-yp)),negative_abs_error=float(abs(vn-yn)),margin=float(vp-vn),margin_abs_error=float(abs(vp-vn-(yp-yn))))
            pair_rows.append(dict(positive_index=pi,negative_index=ni,heads=heads,target_margin=yp-yn,
                positive_twin_gap=float(abs(qp[0]-qp[1])),negative_twin_gap=float(abs(qn[0]-qn[1])),
                passed=all(h['positive_abs_error']<=.25 and h['negative_abs_error']<=1 and h['margin_abs_error']<=1 for h in heads.values())))
        grads={}
        for i in PAIR_INDICES:
            _,g=terminal_gradient(agent,jnp.asarray(na['observations'][[i]]),jnp.asarray(na['boundary'][[i]]),jnp.asarray(na['actions'][[i]]),jnp.asarray(na['rewards'][[i],0]))
            grads[i]=jnp.concatenate([v.ravel() for p,v in jax.tree_util.tree_flatten_with_path(g)[0] if 'VmapMLP_0' in str(p)])
        cos=[float(jnp.vdot(grads[p],grads[n])/(jnp.linalg.norm(grads[p])*jnp.linalg.norm(grads[n])).clip(1e-30)) for p,n in [(383,384),(403,404)]]
        assert frozen(agent)==fixed
        return dict(updates=step,original=original,extra=extra,pairs=pair_rows,local_gate=all(p['passed'] for p in pair_rows),terminal_gate=terminal_gate(original),
            terminal_mse_hidden_gradient_cosines=cos,gradient_note='Raw exact-terminal MSE gradients only, excludes margin auxiliary loss; no optimizer action in diagnosis.',actor_updates=0,frozen_parameters_verified=True)
    results=[];started=time.monotonic()
    for seed,path in zip(SEEDS,paths):
        base=ntemplate.replace(state=serialization.from_bytes(ntemplate.state,path.read_bytes()));fixed=frozen(base)
        sch=load(BAL/f'schedule_{seed}.npz');rngs=[]
        for arm,template in templates.items():
            dest=OUT/f'seed_{seed}'/arm;dest.mkdir(parents=True);agent=adapt_state(base,template);ev=[]
            def checkpoint(step):
                row=assess(agent,step);ev.append(row);write(dest/f'evaluation_{step:06d}.json',row)
                (dest/f'state_{step:06d}.msgpack').write_bytes(serialization.to_bytes(agent.state))
                write(OUT/'status.json',dict(seed=seed,arm=arm,updates=step,actor_updates=0,elapsed_s=time.monotonic()-started))
                print(seed,arm,step,[(round(p['heads']['min']['positive'],3),round(p['heads']['min']['negative'],3)) for p in row['pairs']],flush=True)
            checkpoint(10000)
            with (dest/'learning.jsonl').open('x') as log:
                for t in range(10000):
                    chunks=[]
                    for p,kind in [('prior','success'),('prior','nonterminal'),('online','reject'),('online','success'),('online','nonterminal')]:
                        ix=sch[p+'_'+kind][t];chunk={k:fit[p][k][ix].copy() for k in allkeys}
                        if p=='online':
                            src,ix=(sa,sch['balanced_same_batch'][t]) if kind=='success' else (na,sch['new_'+kind][t])
                            for k in allkeys:chunk[k][:len(ix)]=src[k][ix]
                        chunks.append(chunk)
                    order=sch['order'][t];arr={k:np.concatenate([c[k] for c in chunks])[order] for k in allkeys}
                    for role in [1,2]:assert np.sum(arr['pair_role']==role)==np.sum(arr['pair_role']==-role)
                    r,tr=arr['rewards'][:,0],arr['terminals'][:,0];np.testing.assert_array_equal([np.sum(r<-9),np.sum((r>0)&(tr==1)),np.sum(tr==0)],[64,64,128])
                    agent,info=agent.update(batch_of(arr),networks_to_update=frozenset({'critic'}));step=t+10001
                    if step%500==0:
                        scalars={k:float(v) for k,v in jax.device_get(info['critic']).items()};assert all(np.isfinite(v) for v in scalars.values())
                        log.write(json.dumps(dict(updates=step,actor_updates=0,**scalars))+'\n');log.flush()
                    if step in STEPS:checkpoint(step)
            rngs.append(parameter_digest(agent.state.rng));assert frozen(agent)==fixed
            result=dict(seed=seed,arm=arm,evaluations=ev,additional_updates=10000,actor_updates=0,frozen_parameters_verified=True)
            write(dest/'result.json',result);results.append(result);write(OUT/'partial_results.json',results)
        assert len(set(rngs))==1
    assert hashes=={str(p):digest(p.read_bytes()) for p in files}
    write(OUT/'result.json',dict(completed=True,results=results,actor_updates=0,temperature_updates=0,source_hashes_unchanged=True,heldout30_used=False,actor_training_unlocked=False))
    write(OUT/'status.json',dict(completed=True,trained_runs=9,actor_updates=0,elapsed_s=time.monotonic()-started))

if __name__=='__main__':main()
