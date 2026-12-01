"""Fixed-budget exact-state terminal boundary replay balance; Actor frozen."""
import json
import time
from pathlib import Path
import numpy as np
import jax
import jax.numpy as jnp
from flax import serialization
from tools.gfr21_native_hilserl_critic import ROOT,OUT as SOURCE,KEYS,create,evaluate,terminal_gate,calibration,predict,parameter_digest,digest
from tools.gfr22_native_critic_sampling_control import batch_of,probe_nonterminal
from tools.gfr24_boundary_control import frozen,load,write
from tools.gfr25_frozen_mechanisms import gradient,pack

OUT=ROOT/'outputs/gfr_critic_local_pair_balance_20261128'
PREV=ROOT/'outputs/gfr_critic_success_factorial_20261128'
BOUND=ROOT/'outputs/gfr_native_critic_boundary_coverage_20261128'
START=ROOT/'outputs/gfr_native_critic_sampling_control_20261128'
SEEDS=(2111,2112,2113)
STEPS=(10000,12500,15000,20000)
ARMS=('balanced_distributed','balanced_same_batch')
PAIRS=((383,384),(403,404))

def schedule(seed,data,new,success,pairs):
    """Reproduce GFR26 then change only success coverage slots; store all indices."""
    pools={}
    for p in ['prior','online']:
        r=data[f'fit_{p}_rewards'][:,0];t=data[f'fit_{p}_terminals'][:,0]
        pools[p]={k:np.flatnonzero(m) for k,m in [('reject',r<-9),('success',(r>0)&(t==1)),('nonterminal',t==0)]}
    nr,nt=new['rewards'][:,0],new['terminals'][:,0]
    npools={kind:{b:np.flatnonzero(mask&(new['buckets']==b)) for b in sorted(set(new['buckets'][mask]))}
        for kind,mask in [('reject',nr<-9),('nonterminal',nt==0)]}
    spools={}
    for case in sorted(set(success['cases'])):
        st={}
        for i in np.flatnonzero(success['cases']==case):st.setdefault(success['observations'][i].tobytes(),[]).append(int(i))
        spools[case]=list(st.values())
    allocation={'prior':{'success':32,'nonterminal':96},'online':{'reject':64,'success':32,'nonterminal':32}}
    arrays={p+'_'+k:np.zeros((10000,n),np.int32) for p,classes in allocation.items() for k,n in classes.items()}
    arrays.update(new_reject=np.zeros((10000,32),np.int32),new_nonterminal=np.zeros((10000,16),np.int32),
        base_success=np.zeros((10000,16),np.int32),order=np.zeros((10000,256),np.int32))
    common=np.random.default_rng(seed+24000);aug=np.random.default_rng(seed+240000);srng=np.random.default_rng(seed+260000)
    for step in range(10000):
        for p,classes in allocation.items():
            for kind,n in classes.items():
                arrays[p+'_'+kind][step]=common.choice(pools[p][kind],n,replace=True)
                if p=='online' and kind in npools:
                    keys=list(npools[kind]);chosen=aug.integers(len(keys),size=n//2)
                    arrays['new_'+kind][step]=[aug.choice(npools[kind][keys[j]]) for j in chosen]
                if p=='online' and kind=='success':
                    for j in range(16):
                        states=spools[list(spools)[srng.integers(len(spools))]]
                        arrays['base_success'][step,j]=srng.choice(states[srng.integers(len(states))])
        arrays['order'][step]=common.permutation(256)
    oldcounts=load(PREV/f'seed_{seed}/S_R_N/sample_counts.npz')
    for key in ['reject','nonterminal']:
        np.testing.assert_array_equal(np.bincount(arrays['new_'+key].ravel(),minlength=len(nr)),oldcounts[key])
    np.testing.assert_array_equal(np.bincount(arrays['base_success'].ravel(),minlength=len(success['actions'])),oldcounts['success'])
    # Exclude near-boundary positives from ordinary coverage draws; explicitly
    # insert one per matched negative exposure. Negative schedules never change.
    positives={p['success_index'] for p in pairs}
    bgpools={case:[list(filter(lambda i:i not in positives,st)) for st in sts] for case,sts in spools.items()}
    assert all(st for sts in bgpools.values() for st in sts)
    brng=np.random.default_rng(seed+270000)
    same=arrays['base_success'].copy()
    for step in range(10000):
        for j in range(16):
            if same[step,j] in positives:
                sts=bgpools[list(bgpools)[brng.integers(len(bgpools))]];same[step,j]=brng.choice(sts[brng.integers(len(sts))])
        pos=[]
        for p in pairs:pos += [p['success_index']]*int(np.sum(arrays['new_reject'][step]==p['negative_index']))
        assert len(pos)<=16
        same[step,:len(pos)]=pos
    distributed=same.copy();drng=np.random.default_rng(seed+270001)
    for start in range(0,10000,250):
        block=same[start:start+250].ravel().copy();distributed[start:start+250]=block[drng.permutation(len(block))].reshape(250,16)
    arrays['balanced_same_batch']=same;arrays['balanced_distributed']=distributed
    audit=dict(seed=seed,original_sampler_counts_reproduced=True,pairs=[])
    for p in pairs:
        pi,ni=p['success_index'],p['negative_index']
        nc=int(np.sum(arrays['new_reject']==ni));bc=int(np.sum(arrays['base_success']==pi))
        assert np.sum(same==pi)==np.sum(distributed==pi)==nc
        assert np.all(np.sum(same==pi,axis=1)==np.sum(arrays['new_reject']==ni,axis=1))
        audit['pairs'].append(dict(**p,base_positive_draws=bc,negative_draws=nc,balanced_positive_draws=nc))
    np.testing.assert_array_equal(np.bincount(same.ravel(),minlength=len(success['actions'])),np.bincount(distributed.ravel(),minlength=len(success['actions'])))
    np.savez_compressed(OUT/f'schedule_{seed}.npz',**arrays)
    return arrays,audit

def gradient_audit(agent,data,new,success):
    groups={}
    for k,(pi,ni) in enumerate(PAIRS):
        for name,i in [('positive',pi),('negative',ni)]:groups[f'pair{k}_{name}']={key:new[key][[i]] for key in KEYS}
    groups['boundary_positive']={k:new[k][[p for p,n in PAIRS]] for k in KEYS}
    groups['boundary_negative']={k:new[k][[n for p,n in PAIRS]] for k in KEYS}
    for split in ['fit','validation']:
        arr={k:np.concatenate([data[f'{split}_{p}_{k}'] for p in ['prior','online']]) for k in KEYS}
        mask=(arr['terminals'][:,0]==1)&(arr['rewards'][:,0]>0)
        ids=np.flatnonzero(mask);_,ix=np.unique(np.c_[arr['observations'][ids],arr['actions'][ids]],axis=0,return_index=True);ids=ids[np.sort(ix)]
        groups[split+'_success']={k:v[ids] for k,v in arr.items()}
    # No target-network bootstrap in these gradients: exact terminal rewards.
    grads={};info={}
    for name,arr in groups.items():
        batch,w,n=pack(arr,np.ones(len(arr['actions']))/len(arr['actions']))
        loss,g=gradient(agent,batch['observations']['state'],batch['actions'],batch['rewards'],w)
        hidden=[];h0=[];h1=[];readout=[]
        for path,v in jax.tree_util.tree_flatten_with_path(g)[0]:
            ps=str(path)
            if 'critic' not in ps:continue
            if 'VmapMLP_0' in ps:
                hidden.append(v.ravel());h0.append(v[0].ravel());h1.append(v[1].ravel())
            else:readout.append(v.ravel())
        grads[name]={k:jnp.concatenate(v) for k,v in [('hidden',hidden),('head0_hidden',h0),('head1_hidden',h1),('shared_readout',readout)]}
        info[name]=dict(loss=float(loss),norms={k:float(jnp.linalg.norm(v)) for k,v in grads[name].items()})
    pairs=[('pair0_positive','pair0_negative'),('pair1_positive','pair1_negative'),('boundary_positive','boundary_negative'),
        ('boundary_negative','validation_success'),('boundary_positive','validation_success')]
    cos={}
    for a,b in pairs:
        cos[a+'__'+b]={k:float(jnp.vdot(grads[a][k],grads[b][k])/(jnp.linalg.norm(grads[a][k])*jnp.linalg.norm(grads[b][k])).clip(1e-30)) for k in grads[a]}
    return dict(groups=info,cosines=cos,note='Frozen raw MSE gradients, exact terminal rewards; not historical Adam updates. Actor has no shared hidden parameters with Critic. Validation gradients used only for diagnosis.')

def main():
    OUT.mkdir(exist_ok=False);assert all(d.platform=='gpu' for d in jax.devices())
    data=load(SOURCE/'dataset.npz');new=load(BOUND/'augmentation.npz');success=load(PREV/'success_coverage.npz')
    later=load(BOUND/'later_probe.npz');ls=load(PREV/'later_success_probe.npz');meta=json.loads((BOUND/'augmentation_metadata.json').read_text())
    native=json.loads((SOURCE/'protocol.json').read_text());pairs=[]
    for pi,ni in PAIRS:
        assert meta[pi]['proposal']==meta[ni]['proposal'] and meta[pi]['case']==meta[ni]['case']
        np.testing.assert_array_equal(new['observations'][pi],new['observations'][ni])
        assert new['terminals'][pi,0]==new['terminals'][ni,0]==1 and new['rewards'][pi,0]>0 and new['rewards'][ni,0]<-9
        ix=np.flatnonzero(np.all(success['observations']==new['observations'][pi],axis=1)&np.all(success['actions']==new['actions'][pi],axis=1));assert len(ix)==1
        # Ensure no uncounted duplicate exposure from fixed old buffers.
        for i in [pi,ni]:
            for p in ['prior','online']:
                assert not np.any(np.all(data[f'fit_{p}_observations']==new['observations'][i],axis=1)&np.all(data[f'fit_{p}_actions']==new['actions'][i],axis=1))
        pairs.append(dict(positive_index=pi,negative_index=ni,success_index=int(ix[0]),proposal=meta[pi]['proposal'],case=meta[pi]['case'],
            target_margin=float(new['rewards'][pi,0]-new['rewards'][ni,0]),action_distance=float(np.linalg.norm(new['actions'][pi]-new['actions'][ni]))))
    paths=[START/f'seed_{s}/B_terminal_stratified/state_010000.msgpack' for s in SEEDS]
    refs=[PREV/f'seed_{s}/S_R_N/state_{t:06d}.msgpack' for s in SEEDS for t in STEPS]
    files=[Path(__file__).resolve(),SOURCE/'dataset.npz',BOUND/'augmentation.npz',BOUND/'augmentation_metadata.json',BOUND/'later_probe.npz',PREV/'success_coverage.npz',PREV/'later_success_probe.npz',*paths,*refs,*map(Path,native['official_source_hashes'])]
    hashes={str(p):digest(p.read_bytes()) for p in files};assert all(hashes[p]==h for p,h in native['official_source_hashes'].items())
    proto=dict(pairs=pairs,training_states=2,actor_frozen=True,actor_updates=0,temperature_updates=0,
        seed_list=SEEDS,initial='same paired B10000 incl Adam,target,rng',additional_updates=10000,endpoint=20000,checkpoints=STEPS,
        arms=dict(control='immutable GFR26 S_R_N, same10000 update budget, read-only recalibration',
            balanced_distributed='1:1 actual pair exposure within250-update blocks, successful slots shuffled independently across blocks; all other class counts fixed',
            balanced_same_batch='same successful action multiset as distributed, each pair positive accompanies each matched negative in same batch'),
        unchanged='Original network, inputs128D/actions2D, Adam, TD-MSE, gamma.97, reward, masks, random frozen Actor;64success/64reject/128nonterminal per batch. No pairwise loss or extra features.',
        limitations='Reallocation changes coverage of other successful actions, which is explicitly monitored. Two terminal states only. Three paired sampling seeds, not independent neural initializations. Failure does not prove representational impossibility.',
        local_gate='At final20000, EACH side of EACH pair: success abs error<=.25, rejection abs error<=1; margin error<=1; Q1,Q2,min all pass.',
        global_gate='Original terminal_gate unchanged. Report paired differences and new probes; no validation-driven checkpoint selection.',
        development_no_harm='Predeclared diagnostic tolerance: validation/later success MAE increase<=.1 and rejection MAE increase<=.1 relativecontrol; all seeds checked separately. Not deployment guarantee.',
        heldout30_used=False,hashes=hashes,devices=[str(d) for d in jax.devices()])
    write(OUT/'protocol.json',proto)
    schedules={};audits=[]
    for seed in SEEDS:schedules[seed],a=schedule(seed,data,new,success,pairs);audits.append(a)
    write(OUT/'sampling_audit.json',audits)
    rng=np.random.default_rng(2222);probe_ids={}
    for split in ['fit','validation']:
        probe_ids[split]={}
        for p in ['prior','online']:
            ids=np.flatnonzero(data[f'{split}_{p}_terminals'][:,0]==0);probe_ids[split][p]=np.sort(rng.choice(ids,min(512,len(ids)),replace=False))
    seen=lambda cs:np.array([c.split('/')[0] in ['train_01','train_03','train_05'] for c in cs])
    template=create();start=time.monotonic();results=[]
    pi=[p for p,n in PAIRS];ni=[n for p,n in PAIRS];allpair=pi+ni
    def assess(agent,step):
        original=evaluate(agent,data);extras={};predictions={}
        for name,arr,mask in [('success_coverage',success,np.ones(len(success['actions']),bool)),
            ('new_reject',new,new['rewards'][:,0]<-9),('boundary_success4',new,(new['terminals'][:,0]==1)&(new['rewards'][:,0]>0))]:
            extras[name]=calibration(agent,arr['observations'][mask],arr['actions'][mask],arr['rewards'][mask,0])
        for name,arr in [('later_reject',later),('later_success',ls)]:
            for sub,mask in [('seen',seen(arr['cases'])),('unseen',~seen(arr['cases']))]:extras[name+'_'+sub]=calibration(agent,arr['observations'][mask],arr['actions'][mask],arr['rewards'][mask,0])
        q=predict(agent,new['observations'][allpair],new['actions'][allpair]);pair_rows=[]
        for k,p in enumerate(pairs):
            qp=q[:,k];qn=q[:,k+2];yp=float(new['rewards'][p['positive_index'],0]);yn=float(new['rewards'][p['negative_index'],0]);heads={}
            for h,vp,vn in [('q1',qp[0],qn[0]),('q2',qp[1],qn[1]),('min',qp.min(),qn.min())]:
                heads[h]=dict(positive=float(vp),negative=float(vn),positive_abs_error=float(abs(vp-yp)),negative_abs_error=float(abs(vn-yn)),
                    margin=float(vp-vn),margin_abs_error=float(abs(vp-vn-(yp-yn))))
            passed=all(h['positive_abs_error']<=.25 and h['negative_abs_error']<=1 and h['margin_abs_error']<=1 for h in heads.values())
            pair_rows.append(dict(**p,heads=heads,positive_twin_gap=float(abs(qp[0]-qp[1])),negative_twin_gap=float(abs(qn[0]-qn[1])),passed=passed))
        before=parameter_digest(agent.state)
        ga=gradient_audit(agent,data,new,success)
        assert parameter_digest(agent.state)==before and frozen(agent)==fixed
        return dict(updates=step,original=original,extra=extras,pairs=pair_rows,local_gate=all(p['passed'] for p in pair_rows),
            terminal_gate=terminal_gate(original),gradients=ga,nonterminal=probe_nonterminal(agent,data,probe_ids),actor_updates=0,frozen_parameters_verified=True)
    for seed,path in zip(SEEDS,paths):
        raw=path.read_bytes();initial=template.replace(state=serialization.from_bytes(template.state,raw));fixed=frozen(initial)
        dest=OUT/f'seed_{seed}/control';dest.mkdir(parents=True)
        ev=[]
        for step in STEPS:
            agent=template.replace(state=serialization.from_bytes(template.state,(PREV/f'seed_{seed}/S_R_N/state_{step:06d}.msgpack').read_bytes()))
            row=assess(agent,step);ev.append(row);write(dest/f'evaluation_{step:06d}.json',row)
        results.append(dict(seed=seed,arm='control',reused=True,evaluations=ev,additional_updates=10000))
        schedule_arrays=schedules[seed];rngs=[]
        for arm in ARMS:
            dest=OUT/f'seed_{seed}'/arm;dest.mkdir(parents=True)
            agent=template.replace(state=serialization.from_bytes(template.state,raw));ev=[]
            def checkpoint(step):
                row=assess(agent,step);ev.append(row);write(dest/f'evaluation_{step:06d}.json',row)
                (dest/f'state_{step:06d}.msgpack').write_bytes(serialization.to_bytes(agent.state))
                write(OUT/'status.json',dict(seed=seed,arm=arm,updates=step,actor_updates=0,elapsed_s=time.monotonic()-start))
                print(seed,arm,step,'pair',[(r['heads']['min']['positive'],r['heads']['min']['negative']) for r in row['pairs']],flush=True)
            checkpoint(10000)
            with (dest/'learning.jsonl').open('x') as log:
                for t in range(10000):
                    chunks=[]
                    for p,kind in [('prior','success'),('prior','nonterminal'),('online','reject'),('online','success'),('online','nonterminal')]:
                        ix=schedule_arrays[p+'_'+kind][t];chunk={k:data[f'fit_{p}_{k}'][ix].copy() for k in KEYS}
                        if p=='online':
                            if kind=='success':
                                ix=schedule_arrays[arm][t]
                                for k in KEYS:chunk[k][:16]=success[k][ix]
                            else:
                                ix=schedule_arrays['new_'+kind][t]
                                for k in KEYS:chunk[k][:len(ix)]=new[k][ix]
                        chunks.append(chunk)
                    order=schedule_arrays['order'][t];arr={k:np.concatenate([c[k] for c in chunks])[order] for k in KEYS}
                    r,tr=arr['rewards'][:,0],arr['terminals'][:,0]
                    np.testing.assert_array_equal([np.sum(r<-9),np.sum((r>0)&(tr==1)),np.sum(tr==0)],[64,64,128])
                    agent,info=agent.update(batch_of(arr),networks_to_update=frozenset({'critic'}));step=10001+t
                    if step%500==0:
                        scalars={k:float(v) for k,v in jax.device_get(info['critic']).items()};assert all(np.isfinite(v) for v in scalars.values())
                        log.write(json.dumps(dict(updates=step,actor_updates=0,**scalars))+'\n');log.flush()
                    if step in STEPS:checkpoint(step)
            rngs.append(parameter_digest(agent.state.rng));assert frozen(agent)==fixed
            result=dict(seed=seed,arm=arm,evaluations=ev,additional_updates=10000,actor_updates=0,frozen_parameters_verified=True)
            results.append(result);write(dest/'result.json',result);write(OUT/'partial_results.json',results)
        assert len(set(rngs))==1
    assert hashes=={str(p):digest(p.read_bytes()) for p in files}
    write(OUT/'result.json',dict(completed=True,results=results,actor_updates=0,temperature_updates=0,source_hashes_unchanged=True,heldout30_used=False,actor_training_unlocked=False))
    write(OUT/'status.json',dict(completed=True,trained_runs=6,reused_controls=3,actor_updates=0,elapsed_s=time.monotonic()-start))

if __name__=='__main__':main()
