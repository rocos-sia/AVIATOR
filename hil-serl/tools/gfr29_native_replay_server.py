"""GPU inference for the frozen native critics and their common stochastic actor."""
import json
import sys
from pathlib import Path

import numpy as np
from flax import serialization
from tools.gfr28_critic_adapters import create, predict, jax, jnp, freeze
from tools.gfr21_native_hilserl_critic import parameter_digest

root = Path(__file__).resolve().parents[2] / 'outputs/gfr_critic_feature_margin_ablation_20261128'
assert all(d.platform == 'gpu' for d in jax.devices())
models = {}
actor_hashes = set()
for seed in (2111, 2112, 2113):
    for arm in ('control', 'features_only', 'margin_only'):
        agent = create(arm == 'features_only', arm == 'margin_only')
        path = root / f'seed_{seed}' / arm / 'state_020000.msgpack'
        agent = agent.replace(state=serialization.from_bytes(agent.state, path.read_bytes()))
        models[f'{arm}_{seed}'] = agent
        actor_hashes.add(parameter_digest(agent.state.params['modules_actor']))
assert len(actor_hashes) == 1
print(json.dumps({'actor_hash': actor_hashes.pop()}), flush=True)
for line in sys.stdin:
    req = json.loads(line)
    obs = np.array(req['obs'], np.float32)
    if 'actions' in req:
        actions = np.array(req['actions'], np.float32)
        o = np.repeat(obs[None], len(actions), axis=0)
        c = np.repeat(np.array(req['coeff'], np.float32)[None], len(actions), axis=0)
        result = {key: predict(net, o, c, actions).T.tolist() for key, net in models.items()}
    else:
        key = jax.random.fold_in(jax.random.PRNGKey(req['seed']), req['step'])
        result = np.asarray(agent.sample_actions(freeze({'state': jnp.asarray(obs), 'boundary': jnp.zeros((58,3))}), seed=key)).tolist()
    print(json.dumps(result), flush=True)
