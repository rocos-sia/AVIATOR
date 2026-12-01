"""Isolated experimental adapters; upstream HIL-SERL files stay unchanged."""
from functools import partial
import numpy as np
from tools.gfr21_native_hilserl_critic import (
    jax,jnp,nn,freeze,SACAgent,StateInput,Policy,MLP,ensemblize,GeqLagrangeMultiplier)
from serl_launcher.common.common import default_init

def boundary_features(coeff,actions):
    margins=coeff[...,0]+jnp.einsum('...ki,...i->...k',coeff[...,1:],actions)
    raw=jnp.stack([margins[...,:28].min(-1),margins[...,28:30].min(-1),margins[...,30:].min(-1)],-1)
    return jnp.clip(jnp.arcsinh(raw/jnp.array([.001,.0001,.05])),-20,20)

class FeatureCritic(nn.Module):
    encoder:nn.Module
    network:nn.Module
    enabled:bool=False
    @nn.compact
    def __call__(self,observations,actions,train=False):
        features=boundary_features(observations['boundary'],actions) if self.enabled else jnp.zeros(actions.shape[:-1]+(3,))
        inputs=jnp.concatenate([self.encoder(observations),actions,features],-1)
        hidden=self.network(inputs,train)
        return jnp.squeeze(nn.Dense(1,kernel_init=default_init())(hidden),-1)

class StudyAgent(SACAgent):
    def critic_loss_fn(self,batch,params,rng):
        td,info=super().critic_loss_fn(batch,params,rng)
        # Only the margin arm changes the loss. Roles are training metadata,
        # never an input to either network or the geometry feature calculator.
        if self.config['pair_weight']==0:
            return td,dict(info,td_loss=td,margin_loss=jnp.array(0.),active_pairs=jnp.array(0.))
        q=self.forward_critic(batch['observations'],batch['actions'],rng=rng,grad_params=params)
        roles=batch['pair_role'];total=jnp.array(0.);active=jnp.array(0.)
        for p in (1,2):
            pos=roles==p;neg=roles==-p;np_=pos.sum();nn_=neg.sum();valid=(np_>0)&(nn_>0)
            qp=(q*pos[None]).sum(1)/jnp.maximum(np_,1);qn=(q*neg[None]).sum(1)/jnp.maximum(nn_,1)
            target=(batch['rewards']*pos).sum()/jnp.maximum(np_,1)-(batch['rewards']*neg).sum()/jnp.maximum(nn_,1)
            total+=jnp.mean(((qp-qn)-target)**2)*valid;active+=valid
        margin=total/jnp.maximum(active,1)
        return td+self.config['pair_weight']*margin,dict(info,td_loss=td,margin_loss=margin,active_pairs=active)

def create(feature=False,margin=False):
    kwargs=dict(hidden_dims=[256,256],activations=nn.tanh,use_layer_norm=True,activate_final=True)
    backbone=ensemblize(partial(MLP,**kwargs),2)(name='critic_ensemble')
    critic=FeatureCritic(encoder=StateInput(),network=backbone,enabled=feature,name='critic')
    actor=Policy(encoder=StateInput(),network=MLP(**kwargs),action_dim=2,tanh_squash_distribution=True,
        std_parameterization='exp',std_min=1e-5,std_max=5,name='actor')
    temperature=GeqLagrangeMultiplier(init_value=.01,constraint_shape=(),constraint_type='geq',name='temperature')
    return StudyAgent.create(jax.random.PRNGKey(11),freeze({'state':jnp.zeros((1,128)),'boundary':jnp.zeros((1,58,3))}),jnp.zeros((1,2)),
        actor_def=actor,critic_def=critic,temperature_def=temperature,discount=.97,backup_entropy=False,
        critic_ensemble_size=2,critic_subsample_size=None,image_keys=('state',),augmentation_function=None,
        reward_bias=0.,target_entropy=-1.,pair_weight=.1 if margin else 0.)

def adapt_state(old,template):
    # Pad the first Critic kernels AND all corresponding Adam moments/targets
    # with zero rows. Actor and all pre-existing parameters/moments untouched.
    def pad(v):
        return jnp.pad(v,((0,0),(0,3),(0,0))) if getattr(v,'shape',None)==(2,130,256) else v
    padded=jax.tree_util.tree_map(pad,old.state)
    return template.replace(state=padded.replace(apply_fn=template.state.apply_fn))

def batch_of(arr):
    return freeze(dict(observations=freeze({'state':jnp.asarray(arr['observations']),'boundary':jnp.asarray(arr['boundary'])}),
        actions=jnp.asarray(arr['actions']),next_observations=freeze({'state':jnp.asarray(arr['next_observations']),'boundary':jnp.asarray(arr['next_boundary'])}),
        rewards=jnp.asarray(arr['rewards'][:,0]),masks=jnp.asarray(1-arr['terminals'][:,0]),pair_role=jnp.asarray(arr['pair_role'])))

@jax.jit
def values(agent,o,c,a):return agent.forward_critic(freeze({'state':o,'boundary':c}),a,rng=None,train=False)

def predict(agent,o,c,a):
    chunks=[]
    for start in range(0,len(o),256):
        n=min(256,len(o)-start);pad=lambda v:np.pad(v[start:start+n],[(0,256-n)]+[(0,0)]*(v.ndim-1))
        chunks.append(np.asarray(values(agent,jnp.asarray(pad(o)),jnp.asarray(pad(c)),jnp.asarray(pad(a))))[:,:n])
    return np.concatenate(chunks,1)

def calibration(agent,o,c,a,y):
    if not len(o):return dict(n=0,missing=True)
    q=predict(agent,o,c,a);out={'n':len(o),'twin_abs_gap_mean':float(np.abs(q[0]-q[1]).mean())}
    for name,v in [('q1',q[0]),('q2',q[1]),('min',q.min(0))]:
        e=v-y;out[name]=dict(mae=float(abs(e).mean()),p95_abs=float(np.quantile(abs(e),.95)),prediction_mean=float(v.mean()),target_mean=float(y.mean()))
    return out
