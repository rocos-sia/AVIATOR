"""Read-only learning-curve, exact sampler replay and frozen loss diagnostics."""
import json
from pathlib import Path
import numpy as np
from tools.gfr21_native_hilserl_critic import create,OUT,digest,parameter_digest,KEYS
import jax
import jax.numpy as jnp
from flax import serialization
from flax.core import freeze


def main():
    assert all(d.platform=='gpu' for d in jax.devices())
    inputs=[OUT/p for p in ['dataset.npz','initial_state.msgpack','critic_stage1_state.msgpack','protocol.json']]
    hashes={str(p):digest(p.read_bytes()) for p in inputs}
    with np.load(OUT/'dataset.npz') as z:data={k:z[k] for k in z.files}
    curves={str(step):json.loads((OUT/f'evaluation_{step:06d}.json').read_text()) for step in [0,1000,3000]}
    rng=np.random.default_rng(2111)
    draws={p:np.zeros(len(data['fit_'+p+'_actions']),np.int64) for p in ['prior','online']}
    batches=[]
    for _ in range(3000):
        counts=np.zeros(3,np.int64)
        for p in draws:
            ix=rng.integers(len(draws[p]),size=128);np.add.at(draws[p],ix,1)
            r=data['fit_'+p+'_rewards'][ix,0];t=data['fit_'+p+'_terminals'][ix,0]
            counts+=np.bincount(np.where(r<-9,0,np.where(t==1,1,2)),minlength=3)
        batches.append(counts)
    batches=np.asarray(batches)
    sampling=dict(class_order=['reject','success','nonterminal'],total_draws=batches.sum(0).tolist(),
        mean_per_batch=batches.mean(0).tolist(),batches_without_class=(batches==0).sum(0).tolist(),groups={})
    strata={k:[] for k in ['reject','success','nonterminal']}
    probabilities={k:0. for k in strata}
    weighted_parts={k:[] for k in strata}
    rng=np.random.default_rng(2181)
    for p,seen in draws.items():
        arr={k:data['fit_'+p+'_'+k] for k in KEYS}
        for kind,mask in [('reject',arr['rewards'][:,0]<-9),('success',(arr['terminals'][:,0]==1)&(arr['rewards'][:,0]>0)),('nonterminal',arr['terminals'][:,0]==0)]:
            x=seen[mask]
            sampling['groups'][p+'_'+kind]=dict(rows=len(x),draws=int(x.sum()),
                min_draws=int(x.min()) if len(x) else None,max_draws=int(x.max()) if len(x) else None)
            ids=np.flatnonzero(mask)
            prob=.5*len(ids)/len(seen)
            probabilities[kind]+=prob
            if not len(ids):continue
            if len(ids)>2048:ids=np.sort(rng.choice(ids,2048,replace=False))
            weighted_parts[kind].append((prob,{k:v[ids] for k,v in arr.items()}))
    agent=create();agent=agent.replace(state=serialization.from_bytes(agent.state,(OUT/'critic_stage1_state.msgpack').read_bytes()))
    before=parameter_digest(agent.state.params)
    gradients={};losses={}
    # Each stratum retains its correct expected weight in the original 50:50
    # buffer sampler. Nonterminal gradients are Monte Carlo estimates.
    for kind,parts in weighted_parts.items():
        total_loss=0.;total_grad=None;terms=[]
        for index,(prob,arr) in enumerate(parts):
            batch=freeze(dict(observations=freeze({'state':jnp.asarray(arr['observations'])}),
                actions=jnp.asarray(arr['actions']),next_observations=freeze({'state':jnp.asarray(arr['next_observations'])}),
                rewards=jnp.asarray(arr['rewards'][:,0]),masks=jnp.asarray(1-arr['terminals'][:,0])))
            key=jax.random.PRNGKey(2181+index)
            fn=lambda params:agent.critic_loss_fn(batch,params,key)[0]
            loss,grad=jax.value_and_grad(fn)(agent.state.params)
            flat=jnp.concatenate([v.ravel() for v in jax.tree_util.tree_leaves(grad)])
            total_loss+=prob*float(loss)
            total_grad=prob*flat if total_grad is None else total_grad+prob*flat
            terms.append(dict(probability=prob,rows=len(arr['actions']),loss=float(loss)))
        gradients[kind]=total_grad
        losses[kind]=dict(population_probability=probabilities[kind],conditional_mse=total_loss/probabilities[kind],
            weighted_mse_contribution=total_loss,weighted_gradient_norm=float(jnp.linalg.norm(total_grad)),parts=terms)
    whole=sum(gradients.values())
    interactions={}
    for kind,g in gradients.items():
        rest=whole-g
        interactions[kind]=dict(cosine_with_rest=float(jnp.dot(g,rest)/(jnp.linalg.norm(g)*jnp.linalg.norm(rest)).clip(1e-20)),
            total_plain_descent_increases_this_loss=bool(jnp.dot(g,whole)<0),
            caution='Frozen raw loss gradient diagnostic, not an actual Adam update or proof of historical causation')
    assert before==parameter_digest(agent.state.params)
    assert hashes=={str(p):digest(p.read_bytes()) for p in inputs}
    result=dict(curves=curves,sampling=sampling,final_stratified_loss=losses,gradient_interactions=interactions,
        no_updates=True,actor_updates=0,inputs_unchanged=True,hashes=hashes,
        limits='Only 0/1000/3000 evaluation checkpoints; 3000 is a qualification budget, not demonstrated convergence. Nonterminal targets are bootstraps under a frozen freshly initialized stochastic Actor, not teacher Monte Carlo returns.')
    (OUT/'error_analysis.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(dict(sampling=sampling,losses=losses,interactions=interactions)),flush=True)


if __name__=='__main__':main()
