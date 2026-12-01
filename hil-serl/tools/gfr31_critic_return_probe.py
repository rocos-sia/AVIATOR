"""Audit frozen 60k action rankings under its own DirectOnly continuation."""
import argparse
import json
from pathlib import Path

import numpy as np
from tools.gfr29_feasible_return_audit import rollout
from tools.gfr30_train02_replication import CHECKPOINT, SOURCE, SEEDS, save, digest
from tools.gfr15_critic_alignment import FrozenSAC, make_env, unpack_state, install_guards
from tools.gfr7_n0i_feasibility import assess
from tools.audit_static_collision import CollisionChecker
from tools.gfr1_remount_evaluate import ROOT

OUT=ROOT/'outputs/gfr31_critic_return_probe'
BASE=ROOT/'outputs/gfr29_feasible_return_audit'
DEMOS=ROOT/'outputs/gfr_sac_demo_paired_gpu_20261126/demonstrations'
CASES={'fit':['train_01/traj_0000','train_03/traj_0000'],
       'validation':['train_05/traj_0001','train_07/traj_0001']}
NEW_SEEDS=list(range(3101,3105))

def check_focal(net):
    job=json.loads(SOURCE.read_text())
    old=json.loads((BASE/'train_02__traj_0000_candidates.json').read_text())
    env=make_env(job['record'])
    audit=CollisionChecker(job['record']['true_model'])
    try:
        obs=unpack_state(env,job['state'])
        np.testing.assert_allclose(obs,job['observation'],atol=1e-6,rtol=0)
        actions=[r['action'] for r in old['candidates']]
        assert actions[0]==[1,-1] and actions[3]==[1,.75]
        q=net.values(obs,actions)
        np.testing.assert_allclose(q,old['q']['60000'],atol=1e-5,rtol=0)
        rows=[]
        for i,a in enumerate(actions):
            unpack_state(env,job['state'])
            assert assess(env,a)['feasible']
            runs=[]
            for seed in SEEDS:
                if i in (0,3):
                    k='A' if i==0 else 'B'
                    f=ROOT/f'outputs/gfr30_train02_replication/minus_00/{k}_{seed}.json'
                    r=json.loads(f.read_text())
                else:
                    t=rollout(env,job['state'],a,net,None,seed,audit)
                    assert not t['censored']
                    r=dict(soft_return=t['target'],accepted=t['accepted'],completed=t['completed'])
                runs.append(r)
            rows.append(dict(action=a,q=q[i].tolist(),runs=runs))
        save(OUT/'focal.json',rows)
    finally:
        env.close()

def prepare(net):
    records={r['case']:r for r in json.loads((ROOT/'outputs/gfr_shared_distill_gpu_20261126/dataset/train.json').read_text())['records']}
    jobs=[]
    for split,cases in CASES.items():
        for case in cases:
            record=records[case]
            with np.load(DEMOS/(case.replace('/','__')+'.npz')) as d:
                obs=d['observations'];states=d['states']
                # Broad boundary scan; use late ordinary states to bound the cost of uneventful suffixes.
                joint=obs[:,31]; clearance=obs[:,30]*.01-.005
                ids=np.arange(0,len(obs)-16,5)
                clear_i=ids[np.argmin(clearance[ids])]
                ids=ids[abs(ids-clear_i)>=12]
                joint_i=ids[np.argmin(joint[ids])]
                ids=np.arange(len(obs)-96,len(obs)-16,5)
                ids=ids[(abs(ids-clear_i)>=12)&(abs(ids-joint_i)>=12)]
                normal_i=ids[np.argmax(np.minimum(clearance[ids]/.001,joint[ids]/.005))]
                env=make_env(record)
                try:
                    for kind,i in [('clearance',clear_i),('joint',joint_i),('ordinary',normal_i)]:
                        o=unpack_state(env,states[i]);np.testing.assert_allclose(o,obs[i],atol=1e-6,rtol=0)
                        actor=net.act(o)[0]
                        raw=[actor,d['actions'][i],*[np.array([a,b],np.float32) for a in np.linspace(-1,1,5) for b in np.linspace(-1,1,5)]]
                        pool=[assess(env,a) for a in {np.array(v,np.float32).tobytes():v for v in raw}.values()]
                        valid=[p for p in pool if p['feasible']]
                        ids4=[]
                        if pool[0]['feasible']: ids4.append(0)
                        if valid:
                            m=int(np.argmax([p['score'] for p in valid]))
                            if m not in ids4:ids4.append(m)
                        while len(ids4)<min(4,len(valid)):
                            a=np.array([p['action'] for p in valid])
                            ids4.append(int(np.linalg.norm(a[:,None]-a[ids4],axis=2).min(1).argmax()))
                        chosen=[valid[k] for k in ids4]
                        acts=[p['action'] for p in chosen]
                        jobs.append(dict(split=split,case=case,kind=kind,index=int(i),remaining=len(obs)-int(i),
                            record=record,state=states[i].tolist(),obs=o.tolist(),actions=acts,actor_pass=pool[0]['feasible'],
                            margins=[p['score'] for p in chosen],q=net.values(o,acts).tolist() if acts else [],
                            clearance_m=float(clearance[i]),joint_rad=float(joint[i]),pool_valid=len(valid)))
                finally: env.close()
    save(OUT/'jobs.json',jobs)

def replay(net,index):
    j=json.loads((OUT/'jobs.json').read_text())[index]
    env=make_env(j['record']); audit=CollisionChecker(j['record']['true_model'])
    try:
        rows=[]
        for a in j['actions']:
            runs=[rollout(env,j['state'],a,net,None,s,audit) for s in NEW_SEEDS]
            assert not any(r['censored'] for r in runs)
            rows.append(runs)
        save(OUT/f'runs_{index:02}.json',rows)
    finally: env.close()

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('stage');p.add_argument('indices',nargs='*',type=int);args=p.parse_args()
    install_guards()
    net=FrozenSAC(CHECKPOINT)
    if args.stage=='setup':
        OUT.mkdir(exist_ok=False)
        save(OUT/'protocol.json',dict(checkpoint=digest(CHECKPOINT),focal_seeds=SEEDS,splits=CASES,seeds=NEW_SEEDS,
             selection='training demo anchors: min current clearance, min joint margin >=12 frames away, best normalized margin in last 96..16 steps. Eligible pool: actor, archived teacher, 5x5 grid. Actor if feasible, highest score, farthest-first to four.',
             gate='Material missed opportunity: top min-Q loses >=0.5 mean discounted soft return versus a finite candidate, paired difference exceeds 2 standard errors and opportunity >=0.5 over the worst action. Require occurrence on two distinct trajectories including one outside train_02 before trying repair. Actor frozen.'))
        prepare(net);check_focal(net)
    elif args.stage=='replay':
        for i in args.indices: replay(net,i)
    assert net.unchanged()
