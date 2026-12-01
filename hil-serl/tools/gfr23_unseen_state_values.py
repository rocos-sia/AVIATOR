"""Frozen terminal probes from later existing replay; no data added to training."""
import json
import numpy as np
import jax
from flax import serialization
from tools.gfr21_native_hilserl_critic import ROOT,create,predict,digest,parameter_digest
from tools.gfr23_validation_values import OUT,CONTROL,SEEDS,summary

def main():
    assert not (OUT/'later_state_probe.json').exists()
    assert all(d.platform=='gpu' for d in jax.devices())
    source=ROOT/'outputs/gfr_teacher_feedback_parallel_100k_gpu_20261128/teacher_run/seed_11/dynamic_teacher'
    replay=source/'replay_040000.npz';log=source/'worker_0.jsonl'
    hashes={str(p):digest(p.read_bytes()) for p in [replay,log]}
    with np.load(replay) as d:
        mask=d['online_rewards'][:,0]<-9
        ro=d['online_observations'][mask];ra=d['online_actions'][mask];ry=d['online_rewards'][mask,0]
    key=lambda o,a:np.r_[np.asarray(o,np.float32),np.asarray(a,np.float32)].tobytes()
    lookup={key(o,a):float(y) for o,a,y in zip(ro,ra,ry)}
    rows=[]
    for line in log.open():
        r=json.loads(line)
        if r['event']=='transition' and 20000<r['proposal']<=40000 and not r['proposal_accepted']:
            y=lookup[key(r['observation'],r['proposal_action'])]
            rows.append(dict(case=r['case'],proposal=r['proposal'],observation=r['observation'],
                action=r['proposal_action'],target=y,split='seen_installation' if r['case'].split('/')[0] in ['train_01','train_03','train_05'] else 'unseen_installation'))
    o=np.asarray([r['observation'] for r in rows],np.float32);a=np.asarray([r['action'] for r in rows],np.float32)
    y=np.asarray([r['target'] for r in rows]);template=create();pred={}
    # Verify zero exact training state-action duplicates.
    with np.load(ROOT/'outputs/gfr_native_hilserl_critic_qualification_20261128/dataset.npz') as d:
        trainkeys={key(o,a) for p in ['prior','online'] for o,a in zip(d[f'fit_{p}_observations'],d[f'fit_{p}_actions'])}
    assert not any(key(obs,act) in trainkeys for obs,act in zip(o,a))
    for arm in ['A_uniform','B_terminal_stratified']:
        qq=[]
        for seed in SEEDS:
            path=CONTROL/f'seed_{seed}'/arm/'state_010000.msgpack';hashes[str(path)]=digest(path.read_bytes())
            agent=template.replace(state=serialization.from_bytes(template.state,path.read_bytes()))
            h=parameter_digest(agent.state.params);qq.append(predict(agent,o,a));assert parameter_digest(agent.state.params)==h
        pred[arm]=np.stack(qq)
    groups={}
    for group in ['seen_installation','unseen_installation']+sorted({r['case'].split('/')[0] for r in rows}):
        ids=np.array([i for i,r in enumerate(rows) if r['split']==group or r['case'].split('/')[0]==group])
        groups[group]={arm:summary(q[:,:,ids],y[ids]) for arm,q in pred.items()}
    for i,r in enumerate(rows):r['predictions']={arm:q[:,:,i].tolist() for arm,q in pred.items()}
    assert hashes=={p:digest(__import__('pathlib').Path(p).read_bytes()) for p in hashes}
    out=dict(actor_updates=0,critic_updates=0,rows=rows,groups=groups,hashes=hashes,source_hashes_unchanged=True,
        exact_fit_duplicates=0,scope='Post-hoc diagnostic on existing20k-40k data, not formal heldout30. Behavior Actor changes with collection time, so this does not isolate installation effect causally.')
    (OUT/'later_state_probe.json').write_text(json.dumps(out,indent=2)+'\n')
    print(json.dumps(groups),flush=True)

if __name__=='__main__':main()
