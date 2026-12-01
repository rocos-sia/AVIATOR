"""Original upstream JAX HIL-SERL, state-input adapter, frozen-Actor qualification.

No copied PyTorch Critic, custom Q loss, rank loss, clipping or old optimizer.
Terminal qualification failure stops before expensive continuation ranking and
before any Actor update. Passing terminals alone never unlocks Actor training.
"""
import argparse
from functools import partial
import hashlib
import importlib.metadata
import json
import os
from pathlib import Path
import subprocess
import sys
import time
import traceback

ROOT=Path(__file__).resolve().parents[2]
VENDOR=Path('/home/sun/.local/share/aviator/vendor/hil-serl-original-20261128')
OUT=ROOT/'outputs/gfr_native_hilserl_critic_qualification_20261128'
os.environ.setdefault('XLA_PYTHON_CLIENT_PREALLOCATE','false')
os.environ.setdefault('JAX_PLATFORMS','cuda')
os.environ.setdefault('TF_NUM_INTRAOP_THREADS','1')
os.environ.setdefault('TF_NUM_INTEROP_THREADS','1')
sys.path.insert(0,str(VENDOR/'serl_launcher'))

import numpy as np
import jax
import jax.numpy as jnp
# Upstream calls this removed alias. This is an API spelling compatibility
# bridge only; the original tree operation and upstream files stay unchanged.
if not hasattr(jax,'tree_map'):
    jax.tree_map=jax.tree_util.tree_map
import flax.linen as nn
from flax.core import freeze
from flax import serialization
from serl_launcher.agents.continuous.sac import SACAgent
from serl_launcher.networks.actor_critic_nets import Critic,Policy,ensemblize
from serl_launcher.networks.mlp import MLP
from serl_launcher.networks.lagrange import GeqLagrangeMultiplier

KEYS=('observations','actions','rewards','next_observations','terminals')


def digest(value):
    return hashlib.sha256(value).hexdigest()


def parameter_digest(tree):
    # JIT may reorder Python dictionaries. Compare canonical array contents,
    # not msgpack dictionary serialization order.
    h=hashlib.sha256()
    for path,value in jax.tree_util.tree_flatten_with_path(tree)[0]:
        a=np.asarray(value).copy();a[a==0]=0
        h.update(str(path).encode());h.update(str((a.shape,a.dtype)).encode());h.update(a.tobytes())
    return h.hexdigest()


def write(name,data):
    p=OUT/name;tmp=p.with_suffix(p.suffix+'.tmp')
    tmp.write_text(json.dumps(data,indent=2)+'\n');tmp.replace(p)


class StateInput(nn.Module):
    def __call__(self,observations,train=False,stop_gradient=False):
        state=observations['state']
        return jax.lax.stop_gradient(state) if stop_gradient else state


def create(seed=11):
    # Network composition is the upstream create_pixels composition with only
    # the visual encoder replaced by the existing 128-dimensional state input.
    kwargs=dict(hidden_dims=[256,256],activations=nn.tanh,use_layer_norm=True,activate_final=True)
    backbone=ensemblize(partial(MLP,**kwargs),2)(name='critic_ensemble')
    critic=Critic(encoder=StateInput(),network=backbone,name='critic')
    actor=Policy(encoder=StateInput(),network=MLP(**kwargs),action_dim=2,
        tanh_squash_distribution=True,std_parameterization='exp',std_min=1e-5,std_max=5,name='actor')
    temperature=GeqLagrangeMultiplier(init_value=.01,constraint_shape=(),constraint_type='geq',name='temperature')
    return SACAgent.create(jax.random.PRNGKey(seed),freeze({'state':jnp.zeros((1,128))}),jnp.zeros((1,2)),
        actor_def=actor,critic_def=critic,temperature_def=temperature,
        discount=.97,backup_entropy=False,critic_ensemble_size=2,critic_subsample_size=None,
        image_keys=('state',),augmentation_function=None,reward_bias=0.,target_entropy=-1.)


@jax.jit
def values(agent,o,a):
    return agent.forward_critic(freeze({'state':o}),a,rng=None,train=False)


def predict(agent,o,a):
    chunks=[]
    for start in range(0,len(o),256):
        n=min(256,len(o)-start)
        x=np.zeros((256,128),np.float32);u=np.zeros((256,2),np.float32)
        x[:n]=o[start:start+n];u[:n]=a[start:start+n]
        chunks.append(np.asarray(values(agent,jnp.asarray(x),jnp.asarray(u)))[:,:n])
    return np.concatenate(chunks,axis=1)


def calibration(agent,o,a,y):
    if not len(o):return {'n':0,'missing':True}
    q=predict(agent,o,a);out={'n':len(o)}
    for name,v in [('q1',q[0]),('q2',q[1]),('min',q.min(0))]:
        e=v-y
        out[name]=dict(mae=float(np.abs(e).mean()),p95_abs=float(np.quantile(np.abs(e),.95)),
                       prediction_mean=float(v.mean()),target_mean=float(y.mean()))
    return out


def evaluate(agent,data):
    result={}
    for split in ['fit','validation']:
        arr={k:np.concatenate([data[split+'_'+p+'_'+k] for p in ['prior','online']]) for k in KEYS}
        # Deduplicate equal terminal transitions appearing in both buffers.
        for kind,mask in [('reject',arr['rewards'][:,0]<-9),('success',(arr['terminals'][:,0]==1)&(arr['rewards'][:,0]>0))]:
            ids=np.flatnonzero(mask)
            packed=np.concatenate([arr['observations'][ids],arr['actions'][ids]],axis=1)
            _,unique=np.unique(packed,axis=0,return_index=True);ids=ids[np.sort(unique)]
            result[split+'_'+kind]=calibration(agent,arr['observations'][ids],arr['actions'][ids],arr['rewards'][ids,0])
    result['regression_reject']=calibration(agent,data['regression_observations'],data['regression_actions'],data['regression_rewards'])
    return result


def terminal_gate(metrics):
    checks=[]
    for group in ['validation_reject','validation_success','regression_reject']:
        if not metrics[group].get('n'):
            checks.append(dict(group=group,passed=False,reason='missing data'));continue
        for head in ['q1','q2','min']:
            m=metrics[group][head]
            passed=m['mae'] <= (.25 if group.endswith('success') else 1.)
            if not group.endswith('success'):passed=passed and m['p95_abs']<=2.
            checks.append(dict(group=group,head=head,passed=bool(passed),**m))
    return dict(passed=all(c['passed'] for c in checks),checks=checks)


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--smoke',action='store_true');args=parser.parse_args()
    OUT.mkdir(exist_ok=True)
    assert all(d.platform=='gpu' for d in jax.devices()), 'CUDA required; no CPU fallback'
    official=[VENDOR/'serl_launcher/serl_launcher'/p for p in [
        'agents/continuous/sac.py','networks/actor_critic_nets.py','networks/mlp.py','networks/lagrange.py',
        'common/common.py','common/optimizers.py','utils/launcher.py']]
    hashes={str(p):digest(p.read_bytes()) for p in official}
    clean=subprocess.check_output(['git','status','--porcelain'],cwd=VENDOR,text=True)
    assert clean=='',clean
    protocol=dict(upstream_commit=subprocess.check_output(['git','rev-parse','HEAD'],cwd=VENDOR,text=True).strip(),
        official_source_hashes=hashes,adapter='StateInput: observation[state] is existing physically scaled128D input; action2D [-1,1]; no old running normalization',
        original_classes={c.__name__:str(Path(sys.modules[c.__module__].__file__).resolve()) for c in [SACAgent,Critic,MLP,Policy]},
        hidden_dims=[256,256],activation='tanh',layer_norm=True,discount=.97,backup_entropy=False,
        tau=.005,optimizer='upstream make_optimizer Adam3e-4, no extra gradient clipping',batch_size=256,
        actor_initialization='fresh upstream Policy seed11; frozen throughout qualification',
        critic_initialization='fresh upstream Critic seed11; no old weights or optimizer loaded',
        prior_online_ratio='128+128 uniform; training installations only',updates=3000,
        target='unmodified upstream reward-only one-step TD, frozen stochastic native Actor',
        compatibility='jax.tree_map alias to jax.tree_util.tree_map; upstream source unmodified',
        terminal_gate='each q1/q2/min: reject MAE<=1/P95<=2; success MAE<=.25; validation and regressed trajectories',
        ranking_gate='separate full-return frozen-policy DirectOnly MC at gamma.97, no entropy; >=6 separated pairs across>=2 heldout-from-fit states, >=80% each head/min; censored rollouts excluded',
        execution_order='terminal gate first; on failure stop before continuation ranking; Actor training locked until BOTH gates pass',
        heldout30_used=False,packages={p:importlib.metadata.version(p) for p in ['jax','jaxlib','flax','optax','distrax']},
        devices=[str(d) for d in jax.devices()])
    agent=create()
    params=agent.state.params
    frozen={k:parameter_digest(v) for k,v in params.items() if 'critic' not in k}
    if args.smoke:
        batch=freeze(dict(observations=freeze({'state':jnp.zeros((256,128))}),next_observations=freeze({'state':jnp.ones((256,128))}),
            actions=jnp.zeros((256,2)),rewards=jnp.r_[jnp.full(128,-10.),jnp.ones(128)],masks=jnp.zeros(256)))
        rng=jax.random.PRNGKey(4)
        loss,info=agent.critic_loss_fn(batch,agent.state.params,rng)
        q=agent.forward_critic(batch['observations'],batch['actions'],rng,train=True)
        manual=jnp.mean((q-batch['rewards'][None])**2)
        np.testing.assert_allclose(loss,manual,atol=1e-6,rtol=1e-6)
        nxt,metrics=agent.update(batch,networks_to_update=frozenset({'critic'}))
        assert frozen=={k:parameter_digest(v) for k,v in nxt.state.params.items() if 'critic' not in k}
        assert parameter_digest(params)!=parameter_digest(nxt.state.params)
        assert hashes=={str(p):digest(p.read_bytes()) for p in official}
        write('smoke.json',dict(passed=True,terminal_loss_matches_exact_targets=True,actor_temperature_frozen=True,
                               critic_changed=True,protocol=protocol))
        if (OUT/'error.json').exists():
            (OUT/'error.json').rename(OUT/'resolved_smoke_error.json')
        print('native CUDA smoke passed',flush=True);return
    assert json.loads((OUT/'smoke.json').read_text())['passed']
    assert not (OUT/'protocol.json').exists(), 'Do not overwrite an existing qualification'
    protocol['dataset_sha256']=digest((OUT/'dataset.npz').read_bytes())
    write('protocol.json',protocol)
    (OUT/'initial_state.msgpack').write_bytes(serialization.to_bytes(agent.state))
    with np.load(OUT/'dataset.npz') as z:data={k:z[k] for k in z.files}
    rng=np.random.default_rng(2111);started=time.monotonic()
    write('evaluation_000000.json',evaluate(agent,data))
    with (OUT/'learning.jsonl').open('x') as log:
        for step in range(1,3001):
            raw={}
            ids={p:rng.integers(len(data['fit_'+p+'_actions']),size=128) for p in ['prior','online']}
            for k in KEYS:raw[k]=jnp.asarray(np.concatenate([data['fit_'+p+'_'+k][ids[p]] for p in ids]))
            batch=freeze(dict(observations=freeze({'state':raw['observations']}),actions=raw['actions'],
                next_observations=freeze({'state':raw['next_observations']}),rewards=raw['rewards'][:,0],masks=1-raw['terminals'][:,0]))
            agent,info=agent.update(batch,networks_to_update=frozenset({'critic'}))
            if step%250==0:
                numbers=jax.device_get(info['critic'])
                assert all(np.isfinite(np.asarray(v)).all() for v in numbers.values())
                row=dict(critic_updates=step,actor_updates=0,elapsed_s=time.monotonic()-started,
                    **{k:float(v) for k,v in numbers.items()})
                log.write(json.dumps(row)+'\n');log.flush()
                write('status.json',dict(phase='critic_only_training',execution_completed=False,**row))
                print(json.dumps(row),flush=True)
            if step in [1000,3000]:write(f'evaluation_{step:06d}.json',evaluate(agent,data))
    assert frozen=={k:parameter_digest(v) for k,v in agent.state.params.items() if 'critic' not in k}
    assert hashes=={str(p):digest(p.read_bytes()) for p in official}
    final=json.loads((OUT/'evaluation_003000.json').read_text());gate=terminal_gate(final)
    (OUT/'critic_stage1_state.msgpack').write_bytes(serialization.to_bytes(agent.state))
    # Both gates must pass. A terminal pass requests the next diagnostic stage;
    # it does NOT authorize any policy update by itself.
    result=dict(phase='terminal_pass_ranking_pending' if gate['passed'] else 'stopped_terminal_gate_failed',
        execution_completed=not gate['passed'],terminal_gate=gate,ranking_gate=dict(passed=False,evaluated=False),
        actor_training_unlocked=False,actor_updates=0,actor_temperature_unchanged=True,
        official_sources_unchanged=True,critic_updates=3000,elapsed_s=time.monotonic()-started)
    write('result.json',result);write('status.json',result)
    print(json.dumps(result),flush=True)


if __name__=='__main__':
    try:main()
    except Exception:
        if OUT.exists():write('error.json',dict(error=traceback.format_exc(),actor_training_unlocked=False))
        raise
