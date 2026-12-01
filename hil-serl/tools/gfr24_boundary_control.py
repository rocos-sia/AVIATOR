"""Matched-budget native Critic: old data versus training-only boundary coverage."""
import json
from pathlib import Path
import time
import numpy as np
import jax
from flax import serialization
from tools.gfr21_native_hilserl_critic import ROOT,OUT as SOURCE,KEYS,create,evaluate,terminal_gate,calibration,parameter_digest,digest
from tools.gfr22_native_critic_sampling_control import batch_of,probe_nonterminal

OUT=ROOT/'outputs/gfr_native_critic_boundary_coverage_20261128'
PREVIOUS=ROOT/'outputs/gfr_native_critic_sampling_control_20261128'
SEEDS=(2111,2112,2113)
CHECKS=(10000,12500,15000,20000)

def write(p,x):
    tmp=p.with_suffix(p.suffix+'.tmp');tmp.write_text(json.dumps(x,indent=2)+'\n');tmp.replace(p)

def frozen(agent):
    return {p+':'+k:parameter_digest(v) for p in ['params','target_params'] for k,v in getattr(agent.state,p).items() if 'critic' not in k}

def load(p):
    with np.load(p) as d:return {k:d[k] for k in d.files}

def main():
    assert not (OUT/'training_protocol.json').exists()
    assert (OUT/'data_report.json').exists()
    assert all(d.platform=='gpu' for d in jax.devices())
    protocol=json.loads((OUT/'protocol.json').read_text());native=json.loads((SOURCE/'protocol.json').read_text())
    data=load(SOURCE/'dataset.npz');new=load(OUT/'augmentation.npz');probe=load(OUT/'later_probe.npz')
    pools={}
    for p in ['prior','online']:
        r=data['fit_'+p+'_rewards'][:,0];t=data['fit_'+p+'_terminals'][:,0]
        pools[p]={k:np.flatnonzero(m) for k,m in [('reject',r<-9),('success',(r>0)&(t==1)),('nonterminal',t==0)]}
    nr=new['rewards'][:,0];nt=new['terminals'][:,0]
    newpools={}
    for kind,mask in [('reject',nr<-9),('nonterminal',nt==0)]:
        newpools[kind]={b:np.flatnonzero(mask&(new['buckets']==b)) for b in sorted(set(new['buckets'][mask]))}
        assert newpools[kind] and all(len(ix) for ix in newpools[kind].values())
    rng=np.random.default_rng(2222);probe_ids={}
    for split in ['fit','validation']:
        probe_ids[split]={}
        for p in ['prior','online']:
            ix=np.flatnonzero(data[f'{split}_{p}_terminals'][:,0]==0)
            probe_ids[split][p]=np.sort(rng.choice(ix,min(512,len(ix)),replace=False))
    checkpoints=[PREVIOUS/f'seed_{s}/B_terminal_stratified/state_010000.msgpack' for s in SEEDS]
    files=[SOURCE/'dataset.npz',OUT/'augmentation.npz',OUT/'later_probe.npz',OUT/'protocol.json',Path(__file__).resolve(),*checkpoints]
    files.extend(Path(p) for p in native['official_source_hashes'])
    hashes={str(p):digest(p.read_bytes()) for p in files}
    assert all(hashes[p]==h for p,h in native['official_source_hashes'].items())
    assert hashes[str(SOURCE/'dataset.npz')]==native['dataset_sha256']
    write(OUT/'training_protocol.json',dict(**protocol['planned_training'],hashes=hashes,
        frozen_actor=True,actor_updates=0,temperature_updates=0,devices=[str(d) for d in jax.devices()],
        sampling_detail='Common old minibatch draws and JAX noise matched within seed; independent RNG only for selecting augmentation replacements. Added data and within-class coverage weighting form one intervention.',
        source_native_protocol=native))
    template=create();results=[];started=time.monotonic()
    for seed,path in zip(SEEDS,checkpoints):
        raw=path.read_bytes();initial=template.replace(state=serialization.from_bytes(template.state,raw));fixed=frozen(initial)
        pairrng=[]
        for arm in ['old_data','boundary_augmented']:
            dest=OUT/f'seed_{seed}'/arm;dest.mkdir(parents=True,exist_ok=False)
            agent=template.replace(state=serialization.from_bytes(template.state,raw))
            common=np.random.default_rng(seed+24000);aug=np.random.default_rng(seed+240000)
            evaluations=[]
            def checkpoint(step):
                assert frozen(agent)==fixed
                original=evaluate(agent,data);added={};later={}
                for kind,mask in [('reject',nr<-9),('success',(nr>0)&(nt==1))]:
                    added[kind]=calibration(agent,new['observations'][mask],new['actions'][mask],nr[mask])
                seen=np.array([c.split('/')[0] in ['train_01','train_03','train_05'] for c in probe['cases']])
                for name,mask in [('seen_installation',seen),('unseen_installation',~seen)]:
                    later[name]=calibration(agent,probe['observations'][mask],probe['actions'][mask],probe['rewards'][mask,0])
                for case in sorted(set(probe['cases'])):
                    mask=probe['cases']==case
                    later[case]=calibration(agent,probe['observations'][mask],probe['actions'][mask],probe['rewards'][mask,0])
                row=dict(updates=step,original=original,augmentation=added,later=later,
                    nonterminal=probe_nonterminal(agent,data,probe_ids),terminal_gate=terminal_gate(original),
                    actor_updates=0,frozen_parameters_verified=True)
                evaluations.append(row);write(dest/f'evaluation_{step:06d}.json',row);write(dest/'evaluations.json',evaluations)
                (dest/f'state_{step:06d}.msgpack').write_bytes(serialization.to_bytes(agent.state))
                write(OUT/'status.json',dict(seed=seed,arm=arm,updates=step,actor_updates=0,elapsed_s=time.monotonic()-started))
                print(seed,arm,step,'seenMAE',later['seen_installation']['min']['mae'],flush=True)
            checkpoint(10000)
            # Initial output must reproduce the frozen B reference before training.
            ref=json.loads((PREVIOUS/f'seed_{seed}/B_terminal_stratified/evaluation_010000.json').read_text())['terminal']
            for name,m in ref.items():
                for head in ['q1','q2','min']:
                    np.testing.assert_allclose(evaluations[0]['original'][name][head]['mae'],m[head]['mae'],atol=1e-6,rtol=1e-6)
            allocation={'prior':{'success':32,'nonterminal':96},'online':{'reject':64,'success':32,'nonterminal':32}}
            with (dest/'learning.jsonl').open('x') as log:
                for step in range(10001,20001):
                    chunks=[]
                    for p,classes in allocation.items():
                        for kind,n in classes.items():
                            ids=common.choice(pools[p][kind],n,replace=True)
                            chunk={k:data[f'fit_{p}_{k}'][ids].copy() for k in KEYS}
                            if arm=='boundary_augmented' and p=='online' and kind in ['reject','nonterminal']:
                                nnew=n//2;keys=list(newpools[kind]);chosen=aug.integers(len(keys),size=nnew)
                                ni=np.array([aug.choice(newpools[kind][keys[j]]) for j in chosen])
                                for k in KEYS:chunk[k][:nnew]=new[k][ni]
                            chunks.append(chunk)
                    arr={k:np.concatenate([c[k] for c in chunks]) for k in KEYS}
                    # Same randomized row order in both arms; original/source class totals fixed.
                    order=common.permutation(256);arr={k:v[order] for k,v in arr.items()}
                    r,t=arr['rewards'][:,0],arr['terminals'][:,0]
                    np.testing.assert_array_equal([np.sum(r<-9),np.sum((r>0)&(t==1)),np.sum(t==0)],[64,64,128])
                    agent,info=agent.update(batch_of(arr),networks_to_update=frozenset({'critic'}))
                    if step%500==0:
                        scalars={k:float(v) for k,v in jax.device_get(info['critic']).items()}
                        assert all(np.isfinite(v) for v in scalars.values())
                        log.write(json.dumps(dict(updates=step,actor_updates=0,**scalars))+'\n');log.flush()
                    if step in CHECKS:checkpoint(step)
            pairrng.append(parameter_digest(agent.state.rng));assert frozen(agent)==fixed
            result=dict(seed=seed,arm=arm,additional_updates=10000,actor_updates=0,temperature_updates=0,
                frozen_parameters_verified=True,evaluations=evaluations)
            results.append(result);write(dest/'result.json',result)
        assert pairrng[0]==pairrng[1]
    assert hashes=={str(p):digest(p.read_bytes()) for p in files}
    write(OUT/'result.json',dict(completed=True,results=results,actor_updates=0,source_hashes_unchanged=True,
        native_noise_matched=True,heldout30_used=False,actor_training_unlocked=False))
    write(OUT/'status.json',dict(completed=True,arms_completed=6,actor_updates=0,elapsed_s=time.monotonic()-started))

if __name__=='__main__':main()
