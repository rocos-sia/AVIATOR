"""Read-only exact-terminal pair and exposure audit after the factorial run."""
import json
from pathlib import Path
import numpy as np
import jax
from flax import serialization
from tools.gfr21_native_hilserl_critic import ROOT,create,predict,parameter_digest
from tools.gfr24_boundary_control import load,write

OUT=ROOT/'outputs/gfr_critic_success_factorial_20261128'
BOUND=ROOT/'outputs/gfr_native_critic_boundary_coverage_20261128'

def main():
    assert json.loads((OUT/'result.json').read_text())['completed']
    assert all(d.platform=='gpu' for d in jax.devices())
    a=load(BOUND/'augmentation.npz');s=load(OUT/'success_coverage.npz')
    ids=[382,383,384,385,402,403,404,405]
    template=create();rows=[]
    for seed in [2111,2112,2113]:
        for arm in ['old_data','boundary_augmented','S_only','S_R','S_N','S_R_N']:
            root=BOUND if arm in ['old_data','boundary_augmented'] else OUT
            agent=template.replace(state=serialization.from_bytes(template.state,(root/f'seed_{seed}'/arm/'state_020000.msgpack').read_bytes()))
            before=parameter_digest(agent.state);q=predict(agent,a['observations'][ids],a['actions'][ids]);assert parameter_digest(agent.state)==before
            counts=load(OUT/f'seed_{seed}'/arm/'sample_counts.npz') if root==OUT else None
            pp=[]
            for j,i in enumerate(ids):
                sampled=None
                if counts is not None:
                    if a['rewards'][i,0]<0:sampled=int(counts['reject'][i])
                    else:
                        k=np.flatnonzero(np.all(s['observations']==a['observations'][i],axis=1)&np.all(s['actions']==a['actions'][i],axis=1));assert len(k)==1
                        sampled=int(counts['success'][k[0]])
                pp.append(dict(index=i,action=a['actions'][i].tolist(),target=float(a['rewards'][i,0]),q1=float(q[0,j]),q2=float(q[1,j]),q_min=float(q[:,j].min()),
                    augmentation_draws=sampled,note='Counts from replacement pool only; baseline replay exposure not included.'))
            rows.append(dict(seed=seed,arm=arm,points=pp))
    write(OUT/'boundary_pairs.json',dict(rows=rows,actor_updates=0,critic_updates=0,
        local_boundary_action_distances={f'{i}_{j}':float(np.linalg.norm(a['actions'][i]-a['actions'][j])) for i,j in [(383,384),(403,404)]},
        caveat='Two training states only. Exact terminal targets; gap reflects a discontinuous reject/end reward boundary. Exposure asymmetry is descriptive, not a new controlled causal test.'))
    print('Frozen terminal pair audit complete',flush=True)

if __name__=='__main__':main()
