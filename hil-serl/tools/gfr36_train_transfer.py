"""One supervised source update in raw or state-dependent physical action coordinates."""
import argparse
import copy
from pathlib import Path

import numpy as np
import torch
from tools import gfr29_actor_critic_gradients as prev
from tools.gfr27_seed_pair import feature
from tools.gfr35_collect_events import OUT as EVENTS, read, sha, dump
from tools.gfr3_train_sac_demo import fingerprint
from tools.gfr11_critic_repair import single_step
from tools.gfr3_sac import GAMMA

OUT = Path('outputs/gfr36_train_transfer_20261201')
HORIZONS = (8,32,64)
CIRCLE = np.column_stack((np.cos(np.arange(8)*np.pi/4),np.sin(np.arange(8)*np.pi/4)))


def events():
    assert read(EVENTS/'physics_validation.json')['data_and_model_disjoint']
    rows=[]
    for e in read(EVENTS/'events.json'):
        assert sha(e['file'])==e['feature_sha'] and sha(e['source'])==e['source_sha']
        r=read(Path(e['source']).with_suffix('.json'))['record']
        assert Path(r['trajectory_path']).parent.name=='rl_train'
        with np.load(e['file']) as z:
            rows.append((r,z['states'][-5:],z['features']))
    return rows


def actors_action(actor,obs):
    with torch.no_grad():
        return actor(prev.tensor(obs)).cpu().numpy()


def branch(seed):
    actor,critics,_=prev.networks(seed)
    before=[fingerprint(actor),fingerprint(critics)]
    for rec,states,features in events()[::2]:
        env=prev.make_env(rec); geo=prev.LocalGeometry(rec['true_model'])
        records=[]
        try:
            for idx,(s,x) in enumerate(zip(states,features)):
                a=actors_action(actor,x[:128])
                local=[a]+[np.clip(a+.1*d,-1,1) for d in CIRCLE]
                grid=[np.array([i,j]) for i in (-.75,0,.75) for j in (-.75,0,.75)]
                seen=set()
                for k,proposed in enumerate(local+grid):
                    action=proposed.astype(np.float32)
                    if action.tobytes() in seen: continue
                    seen.add(action.tobytes())
                    with torch.no_grad():
                        q=prev.qvalue(critics,prev.tensor(x)[None],prev.tensor(action)[None]).item()
                    obs=prev.unpack_state(env,s)
                    rewards=[];stop='cap';snap={}
                    okfirst=False
                    for t in range(1,1+max(HORIZONS)):
                        step_action=action if t==1 else actors_action(actor,obs)
                        obs,reward,done,info,ok=single_step(env,geo,step_action)
                        if t==1: okfirst=ok
                        rewards.append(float(reward))
                        if done:
                            stop=info['termination']
                        if t in HORIZONS or done:
                            ret=float(np.dot(rewards,GAMMA**np.arange(len(rewards))))
                            for h in HORIZONS:
                                if t==h or (done and t<=h):
                                    snap[h]=dict(ret=ret,stop=stop if done else 'cap',steps=t)
                        if done: break
                    records.append(dict(state=idx,action=action.tolist(),family='local' if k<len(local) else 'grid',
                                        q=q,first_ok=okfirst,horizons=snap))
        finally:
            env.close()
        assert before==[fingerprint(actor),fingerprint(critics)]
        dump(OUT/f"returns_{seed}_{rec['case'].split('/')[0]}.json",dict(case=rec['case'],seed=seed,
            weights=before,rows=records,discount=GAMMA))
        print('returned',seed,rec['case'],flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('seed',type=int)
    opts=p.parse_args()
    prev.require_memory_limit(); prev.install_guards(); torch.set_num_threads(1)
    OUT.mkdir(parents=True,exist_ok=True)
    branch(opts.seed)
