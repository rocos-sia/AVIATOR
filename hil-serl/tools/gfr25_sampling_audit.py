"""Reconstruct deterministic GFR24 replay draws without neural updates."""
import json
from pathlib import Path
import hashlib
import numpy as np

ROOT=Path(__file__).resolve().parents[2]
OUT=ROOT/'outputs/gfr_boundary_critic_mechanism_audit_20261128'
SOURCE=ROOT/'outputs/gfr_native_hilserl_critic_qualification_20261128'
RUN=ROOT/'outputs/gfr_native_critic_boundary_coverage_20261128'

def load(p):
    with np.load(p) as d:return {k:d[k] for k in d.files}
def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def stat_counts(c,ids):
    z=c[ids]
    return dict(rows=len(z),draws=int(z.sum()),visited=int(np.sum(z>0)),min=int(z.min()) if len(z) else None,max=int(z.max()) if len(z) else None)

def main():
    OUT.mkdir(exist_ok=True);assert not (OUT/'sampling.json').exists()
    d=load(SOURCE/'dataset.npz');n=load(RUN/'augmentation.npz')
    files=[SOURCE/'dataset.npz',RUN/'augmentation.npz',ROOT/'hil-serl/tools/gfr24_boundary_control.py']
    hashes={str(p):digest(p) for p in files}
    pools={}
    for p in ['prior','online']:
        r=d[f'fit_{p}_rewards'][:,0];t=d[f'fit_{p}_terminals'][:,0]
        pools[p]={k:np.flatnonzero(m) for k,m in [('reject',r<-9),('success',(r>0)&(t==1)),('nonterminal',t==0)]}
    nr=n['rewards'][:,0];nt=n['terminals'][:,0]
    npools={k:{b:np.flatnonzero(mask&(n['buckets']==b)) for b in sorted(set(n['buckets'][mask]))}
        for k,mask in [('reject',nr<-9),('nonterminal',nt==0)]}
    allocation={'prior':{'success':32,'nonterminal':96},'online':{'reject':64,'success':32,'nonterminal':32}}
    results=[];saved={}
    for seed in [2111,2112,2113]:
        common=np.random.default_rng(seed+24000);aug=np.random.default_rng(seed+240000)
        counts={arm:{p:np.zeros(len(d[f'fit_{p}_actions']),np.int64) for p in pools} for arm in ['old_data','boundary_augmented']}
        nc=np.zeros(len(nr),np.int64)
        for step in range(10000):
            for p,classes in allocation.items():
                for kind,size in classes.items():
                    ids=common.choice(pools[p][kind],size,replace=True)
                    np.add.at(counts['old_data'][p],ids,1)
                    if p=='online' and kind in npools:
                        size_new=size//2;keys=list(npools[kind]);chosen=aug.integers(len(keys),size=size_new)
                        ni=np.array([aug.choice(npools[kind][keys[j]]) for j in chosen])
                        np.add.at(nc,ni,1);ids=ids[size_new:]
                    np.add.at(counts['boundary_augmented'][p],ids,1)
            common.permutation(256)
        for p in pools:
            ix=pools[p]['success'];np.testing.assert_array_equal(counts['old_data'][p][ix],counts['boundary_augmented'][p][ix])
        rr=dict(seed=seed,success_draws_exactly_identical=True,groups={})
        for arm,bybuffer in counts.items():
            groups={}
            for p,c in bybuffer.items():
                for kind,ids in pools[p].items():groups[p+'_'+kind]=stat_counts(c,ids)
                for threshold in [.95,.99]:
                    ids=np.flatnonzero((d[f'fit_{p}_terminals'][:,0]==0)&(d[f'fit_{p}_observations'][:,39]>=threshold))
                    groups[p+f'_nonterminal_progress_ge_{threshold}']=stat_counts(c,ids)
                saved[f'{seed}_{arm}_{p}']=c
            if arm=='boundary_augmented':
                for kind,mask in [('reject',nr<-9),('nonterminal',nt==0)]:groups['new_'+kind]=stat_counts(nc,np.flatnonzero(mask))
                for threshold in [.95,.99]:groups[f'new_nonterminal_progress_ge_{threshold}']=stat_counts(nc,np.flatnonzero((nt==0)&(n['observations'][:,39]>=threshold)))
            rr['groups'][arm]=groups
        saved[f'{seed}_new']=nc;results.append(rr);print('sampling replayed',seed,flush=True)
    assert hashes=={str(p):digest(p) for p in files}
    np.savez_compressed(OUT/'sampling_counts.npz',**saved)
    (OUT/'sampling.json').write_text(json.dumps(dict(results=results,hashes=hashes,source_hashes_unchanged=True,
        actor_updates=0,critic_updates=0,note='Exact deterministic sampler reconstruction from source and RNG seeds, not new training. Progress>=.95/.99 is a near-end proxy, not proof of high return under the frozen random Actor.'),indent=2)+'\n')

if __name__=='__main__':main()
