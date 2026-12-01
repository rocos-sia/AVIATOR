"""Frozen-Actor 2x2 replay experiment after training-only success coverage repair."""
import json
import time
from pathlib import Path
import numpy as np
import jax
from flax import serialization
from tools.gfr21_native_hilserl_critic import ROOT,OUT as SOURCE,KEYS,create,evaluate,terminal_gate,calibration,predict,parameter_digest,digest
from tools.gfr22_native_critic_sampling_control import batch_of,probe_nonterminal
from tools.gfr24_boundary_control import frozen,load,write

OUT=ROOT/'outputs/gfr_critic_success_factorial_20261128'
BOUND=ROOT/'outputs/gfr_native_critic_boundary_coverage_20261128'
PREV=ROOT/'outputs/gfr_native_critic_sampling_control_20261128'
SEEDS=(2111,2112,2113)
CHECKS=(10000,12500,15000,20000)
ARMS={'S_only':(False,False),'S_R':(True,False),'S_N':(False,True),'S_R_N':(True,True)}

def main():
    assert not (OUT/'training_protocol.json').exists()
    assert all(d.platform=='gpu' for d in jax.devices()),'CUDA required'
    data=load(SOURCE/'dataset.npz');new=load(BOUND/'augmentation.npz')
    success=load(OUT/'success_coverage.npz');later=load(BOUND/'later_probe.npz');ls=load(OUT/'later_success_probe.npz')
    native=json.loads((SOURCE/'protocol.json').read_text())
    paths=[PREV/f'seed_{s}/B_terminal_stratified/state_010000.msgpack' for s in SEEDS]
    refs=[BOUND/f'seed_{s}'/a/f'state_{t:06d}.msgpack' for s in SEEDS for a in ['old_data','boundary_augmented'] for t in CHECKS]
    files=[Path(__file__).resolve(),SOURCE/'dataset.npz',BOUND/'augmentation.npz',BOUND/'later_probe.npz',OUT/'success_coverage.npz',OUT/'later_success_probe.npz',*paths,*refs,*map(Path,native['official_source_hashes'])]
    hashes={str(p):digest(p.read_bytes()) for p in files}
    assert all(hashes[p]==h for p,h in native['official_source_hashes'].items())
    pools={}
    for p in ['prior','online']:
        r=data[f'fit_{p}_rewards'][:,0];t=data[f'fit_{p}_terminals'][:,0]
        pools[p]={k:np.flatnonzero(mask) for k,mask in [('reject',r<-9),('success',(r>0)&(t==1)),('nonterminal',t==0)]}
    nr,nt=new['rewards'][:,0],new['terminals'][:,0]
    npools={kind:{b:np.flatnonzero(mask&(new['buckets']==b)) for b in sorted(set(new['buckets'][mask]))}
        for kind,mask in [('reject',nr<-9),('nonterminal',nt==0)]}
    # Equal case then equal state then equal accepted action, avoiding grid multiplicity bias.
    spools={}
    for case in sorted(set(success['cases'])):
        ids=np.flatnonzero(success['cases']==case);states={}
        for i in ids:states.setdefault(success['observations'][i].tobytes(),[]).append(int(i))
        spools[case]=list(states.values())
    rng=np.random.default_rng(2222);probe_ids={}
    for split in ['fit','validation']:
        probe_ids[split]={}
        for p in ['prior','online']:
            ix=np.flatnonzero(data[f'{split}_{p}_terminals'][:,0]==0)
            probe_ids[split][p]=np.sort(rng.choice(ix,min(512,len(ix)),replace=False))
    protocol=dict(actor_frozen=True,temperature_frozen=True,actor_updates=0,
        start='paired B10000 incl Adam/target/rng',additional_updates=10000,final_updates=20000,
        seeds=SEEDS,arms=ARMS,checks=CHECKS,primary_endpoint=20000,
        old_controls='Reuse immutable GFR24 old_data/boundary_augmented checkpoints, identical start and10000 updates; recalibrate new probes without training.',
        success_rule='Replace16 of32 online success slots with coverage pool; prior32 and remaining online16 old success retained. Equal case/state/action hierarchy. Online slot name does not imply original buffer provenance.',
        boundary_rule='R replaces32/64 online reject, N replaces16/32 online nonterminal. Fixed original GFR24 bucket sampling.',
        class_totals=dict(reject=64,success=64,nonterminal=128),
        pairing='Old sampler and permutation identical to GFR24. Draw BOTH boundary replacement streams in EVERY arm, even unused, to match GFR24 augmented stream. Success has its own shared RNG. Same JAX noise across arms.',
        unchanged='128Dstate,2Daction,256x256TanhLayerNorm,Adam,gamma.97,noentropybackup,original rewards/terminal rules; no validation-driven selection',
        full_gate='Original terminal_gate unchanged: success MAE<=.25; rejected MAE<=1,p95<=2 for both heads/min, incl regression. Also report later success and later rejects separately.',
        heldout30_used=False,hashes=hashes,devices=[str(d) for d in jax.devices()])
    write(OUT/'training_protocol.json',protocol)
    seen=lambda cs:np.array([c.split('/')[0] in ['train_01','train_03','train_05'] for c in cs])
    template=create();results=[];start=time.monotonic()
    # Exact terminal same-state margins at the two boundary endpoint anchors.
    success_ix=np.flatnonzero((nt==1)&(nr>0));terminal_pairs=[]
    for i in success_ix:
        for j in np.flatnonzero((nr<-9)&np.all(new['observations']==new['observations'][i],axis=1)):terminal_pairs.append((int(i),int(j)))
    def assess(agent,step):
        original=evaluate(agent,data)
        extras={}
        for name,arr,mask in [('success_coverage',success,np.ones(len(success['actions']),bool)),
                              ('new_reject',new,nr<-9),('boundary_success4',new,(nt==1)&(nr>0))]:
            extras[name]=calibration(agent,arr['observations'][mask],arr['actions'][mask],arr['rewards'][mask,0])
        for name,arr in [('later_reject',later),('later_success',ls)]:
            for sub,mask in [('seen',seen(arr['cases'])),('unseen',~seen(arr['cases']))]:
                extras[name+'_'+sub]=calibration(agent,arr['observations'][mask],arr['actions'][mask],arr['rewards'][mask,0])
            extras[name+'_per_case']={c:calibration(agent,arr['observations'][arr['cases']==c],arr['actions'][arr['cases']==c],arr['rewards'][arr['cases']==c,0]) for c in sorted(set(arr['cases']))}
        qa=predict(agent,new['observations'][success_ix],new['actions'][success_ix]);qb=predict(agent,new['observations'],new['actions'])
        margins=[]
        for i,j in terminal_pairs:
            margins.append(dict(positive_index=i,negative_index=j,target=float(nr[i]-nr[j]),
                q1=float(qb[0,i]-qb[0,j]),q2=float(qb[1,i]-qb[1,j]),min=float(qb[:,i].min()-qb[:,j].min())))
        assert frozen(agent)==fixed
        return dict(updates=step,original=original,extra=extras,exact_terminal_pair_margins=margins,
            pair_note='Both positive and negative terminate; exact reward difference, training-state diagnostic, NOT independent validation.',
            nonterminal=probe_nonterminal(agent,data,probe_ids),terminal_gate=terminal_gate(original),actor_updates=0,frozen_parameters_verified=True)
    for seed,path in zip(SEEDS,paths):
        raw=path.read_bytes();initial=template.replace(state=serialization.from_bytes(template.state,raw));fixed=frozen(initial)
        # Read-only evaluation of archived controls on identical new probes.
        for ref in ['old_data','boundary_augmented']:
            ev=[]
            for step in CHECKS:
                agent=template.replace(state=serialization.from_bytes(template.state,(BOUND/f'seed_{seed}'/ref/f'state_{step:06d}.msgpack').read_bytes()))
                ev.append(assess(agent,step))
            results.append(dict(seed=seed,arm=ref,reused_control=True,additional_updates=10000,evaluations=ev))
        rngs=[]
        for arm,(use_r,use_n) in ARMS.items():
            dest=OUT/f'seed_{seed}'/arm;dest.mkdir(parents=True,exist_ok=False)
            agent=template.replace(state=serialization.from_bytes(template.state,raw))
            common=np.random.default_rng(seed+24000);aug=np.random.default_rng(seed+240000);srng=np.random.default_rng(seed+260000)
            ev=[];scount=np.zeros(len(success['actions']),np.int64);ncount={k:np.zeros(len(nr),np.int64) for k in npools}
            def checkpoint(step):
                row=assess(agent,step);ev.append(row);write(dest/f'evaluation_{step:06d}.json',row)
                (dest/f'state_{step:06d}.msgpack').write_bytes(serialization.to_bytes(agent.state))
                write(OUT/'status.json',dict(seed=seed,arm=arm,updates=step,actor_updates=0,elapsed_s=time.monotonic()-start))
                print(seed,arm,step,'val success',row['original']['validation_success']['min']['mae'],'reject',row['original']['validation_reject']['min']['mae'],flush=True)
            checkpoint(10000)
            with (dest/'learning.jsonl').open('x') as log:
                for step in range(10001,20001):
                    chunks=[]
                    for p,classes in {'prior':{'success':32,'nonterminal':96},'online':{'reject':64,'success':32,'nonterminal':32}}.items():
                        for kind,n in classes.items():
                            ix=common.choice(pools[p][kind],n,replace=True)
                            chunk={k:data[f'fit_{p}_{k}'][ix].copy() for k in KEYS}
                            if p=='online' and kind in npools:
                                keys=list(npools[kind]);chosen=aug.integers(len(keys),size=n//2)
                                ni=np.array([aug.choice(npools[kind][keys[j]]) for j in chosen])
                                enabled=use_r if kind=='reject' else use_n
                                if enabled:
                                    for k in KEYS:chunk[k][:n//2]=new[k][ni]
                                    np.add.at(ncount[kind],ni,1)
                            if p=='online' and kind=='success':
                                keys=list(spools);ni=[]
                                for _ in range(16):
                                    states=spools[keys[srng.integers(len(keys))]];ni.append(srng.choice(states[srng.integers(len(states))]))
                                for k in KEYS:chunk[k][:16]=success[k][ni]
                                np.add.at(scount,ni,1)
                            chunks.append(chunk)
                    arr={k:np.concatenate([c[k] for c in chunks]) for k in KEYS};order=common.permutation(256);arr={k:v[order] for k,v in arr.items()}
                    r,t=arr['rewards'][:,0],arr['terminals'][:,0]
                    np.testing.assert_array_equal([np.sum(r<-9),np.sum((r>0)&(t==1)),np.sum(t==0)],[64,64,128])
                    agent,info=agent.update(batch_of(arr),networks_to_update=frozenset({'critic'}))
                    if step%500==0:
                        scalars={k:float(v) for k,v in jax.device_get(info['critic']).items()};assert all(np.isfinite(v) for v in scalars.values())
                        log.write(json.dumps(dict(updates=step,actor_updates=0,**scalars))+'\n');log.flush()
                    if step in CHECKS:checkpoint(step)
            rngs.append(parameter_digest(agent.state.rng));assert frozen(agent)==fixed
            np.savez_compressed(dest/'sample_counts.npz',success=scount,**ncount)
            result=dict(seed=seed,arm=arm,additional_updates=10000,actor_updates=0,evaluations=ev,frozen_parameters_verified=True)
            write(dest/'result.json',result);results.append(result);write(OUT/'partial_results.json',results)
        assert len(set(rngs))==1
        counts=[load(OUT/f'seed_{seed}'/a/'sample_counts.npz')['success'] for a in ARMS]
        assert all(np.array_equal(counts[0],x) for x in counts)
    assert hashes=={str(p):digest(p.read_bytes()) for p in files}
    write(OUT/'result.json',dict(completed=True,results=results,actor_updates=0,temperature_updates=0,source_hashes_unchanged=True,actor_training_unlocked=False,heldout30_used=False))
    write(OUT/'status.json',dict(completed=True,trained_runs=12,reused_controls=6,actor_updates=0,elapsed_s=time.monotonic()-start))

if __name__=='__main__':main()
