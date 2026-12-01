"""Paired frozen-Actor continuation: more updates versus terminal resampling.

Both arms restore the exact same native HIL-SERL state, including target Qs,
Adam moments and JAX RNG. Only training replay selection differs. No Actor or
temperature gradients, new labels, validation selection or online interaction.
"""
import json
from pathlib import Path
import time
import traceback
import numpy as np
import jax
import jax.numpy as jnp
from flax import serialization
from flax.core import freeze
from tools.gfr21_native_hilserl_critic import (
    ROOT, OUT as SOURCE, KEYS, create, evaluate, terminal_gate, predict,
    digest, parameter_digest,
)

OUT=ROOT/'outputs/gfr_native_critic_sampling_control_20261128'
SEEDS=(2111,2112,2113)
CHECKS=(3000,4000,6000,8000,10000)


def write(path,obj):
    tmp=path.with_suffix(path.suffix+'.tmp')
    tmp.write_text(json.dumps(obj,indent=2)+'\n');tmp.replace(path)


def frozen_parts(agent):
    return {k:parameter_digest(v) for k,v in agent.state.params.items() if 'critic' not in k}


def batch_of(arr):
    return freeze(dict(observations=freeze({'state':jnp.asarray(arr['observations'])}),
        actions=jnp.asarray(arr['actions']),next_observations=freeze({'state':jnp.asarray(arr['next_observations'])}),
        rewards=jnp.asarray(arr['rewards'][:,0]),masks=jnp.asarray(1-arr['terminals'][:,0])))


def probe_nonterminal(agent,data,probe_ids):
    result={}
    for split,indices in probe_ids.items():
        arr={k:np.concatenate([data[split+'_'+p+'_'+k][indices[p]] for p in ['prior','online']]) for k in KEYS}
        q=predict(agent,arr['observations'],arr['actions'])
        loss,info=agent.critic_loss_fn(batch_of(arr),agent.state.params,jax.random.PRNGKey(2222))
        upper=11-10*arr['observations'][:,39]
        result[split]=dict(n=len(upper),q_min_mean=float(q.min(0).mean()),
            q_min_above_return_upper_fraction=float(np.mean(q.min(0)>upper+1e-4)),
            td_mse=float(loss),mean_target=float(info['target_qs']),
            note='Fixed observations/actions/noise; own moving target Q. TD self-consistency, NOT ground-truth value accuracy.')
    return result


def main():
    assert not OUT.exists(), 'Preserve existing experiment results'
    OUT.mkdir()
    assert all(d.platform=='gpu' for d in jax.devices()), 'CUDA only'
    old=json.loads((SOURCE/'protocol.json').read_text())
    assert old['discount']==.97 and old['activation']=='tanh'
    sources=[SOURCE/'dataset.npz',SOURCE/'critic_stage1_state.msgpack',SOURCE/'protocol.json',
             Path(__file__).resolve(),ROOT/'hil-serl/tools/gfr21_native_hilserl_critic.py']
    sources.extend(Path(p) for p in old['official_source_hashes'])
    hashes={str(p):digest(p.read_bytes()) for p in sources}
    assert all(hashes[p]==h for p,h in old['official_source_hashes'].items())
    assert hashes[str(SOURCE/'dataset.npz')]==old['dataset_sha256']
    raw_state=(SOURCE/'critic_stage1_state.msgpack').read_bytes()
    template=create()
    initial=template.replace(state=serialization.from_bytes(template.state,raw_state))
    fixed=frozen_parts(initial)
    initial_fingerprint=parameter_digest(initial.state.params)
    with np.load(SOURCE/'dataset.npz') as z:data={k:z[k] for k in z.files}
    pools={}
    for p in ['prior','online']:
        r=data['fit_'+p+'_rewards'][:,0];t=data['fit_'+p+'_terminals'][:,0]
        pools[p]={k:np.flatnonzero(m) for k,m in [('reject',r<-9),('success',(t==1)&(r>0)),('nonterminal',t==0)]}
    # Keep BOTH original replay buffers at 128 per batch and retain all classes
    # present in each buffer. Prior has no rejected actions.
    allocation={'prior':{'success':32,'nonterminal':96},'online':{'reject':64,'success':32,'nonterminal':32}}
    for p,classes in allocation.items():
        for k in classes:assert len(pools[p][k])>0
    rng=np.random.default_rng(2222)
    probe_ids={}
    for split in ['fit','validation']:
        probe_ids[split]={}
        for p in ['prior','online']:
            ids=np.flatnonzero(data[split+'_'+p+'_terminals'][:,0]==0)
            probe_ids[split][p]=np.sort(rng.choice(ids,min(512,len(ids)),replace=False))
    protocol=dict(start_updates=3000,additional_updates_per_arm=7000,final_updates=10000,
        evaluation_updates=list(CHECKS),sampling_seeds=list(SEEDS),
        seed_interpretation='Three replay-sampling continuations from ONE initial network checkpoint, not three independent training initializations.',
        native_protocol=old,initial_state_sha256=digest(raw_state),initial_parameters=initial_fingerprint,
        initial_frozen_parts=fixed,
        A='Original uniform128 prior +128 online, exact RNG continuation for2111.',
        B='128 prior +128 online with64 rejects/64 successes/128 nonterminal per batch.',
        B_allocation=allocation,importance_weights=False,
        objective_note='B intentionally changes the effective replay-weighted objective, not the native MSE formula. This is not a pure variance-reduction comparison.',
        shared_conditions='Exact initial live/target Q, Adam state, frozen Actor/temperature, JAX sampling RNG, source data, rewards, gamma, loss, batch size, update budget.',
        frozen_actor=True,actor_updates=0,temperature_updates=0,
        primary_endpoint='10000 updates, pre-existing terminal_gate on both heads and min; all intermediate results retained, no best-checkpoint selection.',
        safety_scope='Offline Critic only; no new environments, no heldout30, no Actor training even if terminal gate passes.',
        nonterminal_monitor='Fixed-data own-target TD residual and reward upper-bound violations; not MC calibration.',
        source_hashes=hashes,device=[str(d) for d in jax.devices()])
    write(OUT/'protocol.json',protocol)
    start=time.monotonic();all_results=[]
    base_eval=evaluate(initial,data)
    reference=json.loads((SOURCE/'evaluation_003000.json').read_text())
    # Meaningful restoration check before any new update.
    for group in base_eval:
        for head in ['q1','q2','min']:
            for metric in ['mae','p95_abs','prediction_mean','target_mean']:
                np.testing.assert_allclose(base_eval[group][head][metric],reference[group][head][metric],rtol=1e-6,atol=1e-6)
    for seed in SEEDS:
        paired_rng_finals=[]
        for arm in ['A_uniform','B_terminal_stratified']:
            dest=OUT/f'seed_{seed}'/arm;dest.mkdir(parents=True)
            agent=template.replace(state=serialization.from_bytes(template.state,raw_state))
            assert parameter_digest(agent.state.params)==initial_fingerprint
            rng=np.random.default_rng(seed)
            # For2111 this reconstructs the exact sampler RNG after stage1.
            # Apply the same warmup advancement to all paired sampling seeds.
            for _ in range(3000):
                for p in ['prior','online']:rng.integers(len(data['fit_'+p+'_actions']),size=128)
            totals=np.zeros(3,np.int64);evaluations=[]
            def checkpoint(step):
                assert frozen_parts(agent)==fixed
                row=dict(updates=step,terminal=evaluate(agent,data),nonterminal=probe_nonterminal(agent,data,probe_ids))
                row['terminal_gate']=terminal_gate(row['terminal'])
                evaluations.append(row);write(dest/f'evaluation_{step:06d}.json',row)
                write(dest/'evaluations.json',evaluations)
                (dest/f'state_{step:06d}.msgpack').write_bytes(serialization.to_bytes(agent.state))
                write(OUT/'status.json',dict(phase='critic_only_control',seed=seed,arm=arm,updates=step,
                    actor_updates=0,terminal_gate=row['terminal_gate']['passed'],elapsed_s=time.monotonic()-start))
                print(json.dumps(dict(seed=seed,arm=arm,updates=step,passed=row['terminal_gate']['passed'])),flush=True)
            checkpoint(3000)
            with (dest/'learning.jsonl').open('x') as log:
                for step in range(3001,10001):
                    ix={}
                    for p in ['prior','online']:
                        if arm=='A_uniform':
                            ix[p]=rng.integers(len(data['fit_'+p+'_actions']),size=128)
                        else:
                            ix[p]=np.concatenate([rng.choice(pools[p][k],size=n,replace=True) for k,n in allocation[p].items()])
                            rng.shuffle(ix[p])
                    arr={k:np.concatenate([data['fit_'+p+'_'+k][ix[p]] for p in ['prior','online']]) for k in KEYS}
                    r,t=arr['rewards'][:,0],arr['terminals'][:,0]
                    counts=np.bincount(np.where(r<-9,0,np.where(t==1,1,2)),minlength=3);totals+=counts
                    if arm!='A_uniform':np.testing.assert_array_equal(counts,[64,64,128])
                    agent,info=agent.update(batch_of(arr),networks_to_update=frozenset({'critic'}))
                    if step%500==0:
                        numbers={k:float(v) for k,v in jax.device_get(info['critic']).items()}
                        assert all(np.isfinite(v) for v in numbers.values())
                        log.write(json.dumps(dict(updates=step,actor_updates=0,sampled_class_totals=totals.tolist(),**numbers))+'\n');log.flush()
                    if step in CHECKS:checkpoint(step)
            assert frozen_parts(agent)==fixed
            paired_rng_finals.append(parameter_digest(agent.state.rng))
            result=dict(seed=seed,arm=arm,actor_updates=0,temperature_updates=0,frozen_parts_unchanged=True,
                additional_updates=7000,total_updates=10000,sampled_class_totals=totals.tolist(),
                final_terminal_gate=evaluations[-1]['terminal_gate'],evaluations=evaluations)
            write(dest/'result.json',result);all_results.append(result)
        assert paired_rng_finals[0]==paired_rng_finals[1], 'Native noise streams diverged'
    assert hashes=={str(p):digest(p.read_bytes()) for p in sources}
    result=dict(execution_completed=True,actor_updates=0,temperature_updates=0,
        source_hashes_unchanged=True,shared_native_rng_verified=True,results=all_results,
        note='No Actor unlocked; terminal calibration and ranking are separate gates. No MC ranking performed here.')
    write(OUT/'result.json',result);write(OUT/'status.json',dict(phase='finished',execution_completed=True,
        actor_updates=0,arms_completed=6,elapsed_s=time.monotonic()-start))


if __name__=='__main__':
    try:main()
    except Exception:
        if OUT.exists():write(OUT/'error.json',dict(error=traceback.format_exc(),actor_updates=0))
        raise
