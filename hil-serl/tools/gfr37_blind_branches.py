"""Training-only, outcome-first mining. No Critic is instantiated or queried here."""
import argparse
from pathlib import Path
import hashlib
import numpy as np
import torch
from scipy.optimize import linear_sum_assignment
from tools.gfr1_remount_evaluate import dump,sha
from tools.gfr2_teacher import make_env
from tools.gfr3_demo_transitions import pack_state,unpack_state
from tools.gfr3_sac import GaussianActor
from tools.gfr4_common import require_memory_limit
from tools.gfr11_critic_repair import single_step
from tools.gfr1_train_direct_only import install_guards
from tools.gfr27_seed_pair import feature, LocalGeometry
from tools.gfr28_checkpoint_regression import ROOT, OUT as REPLAY,read
from tools.gfr35_verify_events import command
from tools.gfr3_train_sac_demo import fingerprint

OUT=Path('outputs/gfr37_blind_branches_20261201')
H=192
HORIZONS=(8,32,64,128,192)
DIRECTIONS=np.array([[0,-1],[0,1],[-1,0],[1,0]],float)
SEEDS=(11,23)

def protocol():
    OUT.mkdir(exist_ok=True,parents=True)
    records=read(Path('outputs/gfr_recovery_imitation_gpu_20261130/records.json'))
    held=Path('/home/sun/Documents/GitHub/AVIATOR/outputs/gfr_shared_distill_gpu_20261126/dataset/heldout.json')
    reserved=records+read(held)['records']
    exclude={command(r['trajectory_path']) for r in reserved}
    models={sha(r['true_model']) for r in reserved}
    excluded_paths={c.split('/')[1] for c in read(Path('outputs/gfr36_train_transfer_20261201/frames_23.json'))['cases']}
    bank={}
    for p in sorted(Path('outputs').glob('gfr_braking_collection*/*.json')):
        if not p.name.startswith('train_') or '__traj_' not in p.name: continue
        d=read(p);rec=d['record'];inst,traj=rec['case'].split('/')
        if traj in excluded_paths or d['accepted']<4:continue
        assert Path(rec['trajectory_path']).parent.name=='rl_train'
        bank[inst,traj]=(p,d)
    installs=sorted({i for i,t in bank});trajs=sorted({t for i,t in bank})
    slots=[(i,k) for k in range(4) for i in installs]
    rng=np.random.default_rng(371001)
    cost=rng.random((len(slots),len(trajs)))
    for j,(i,k) in enumerate(slots):
        for n,t in enumerate(trajs):
            if (i,t) not in bank:cost[j,n]+=1e5;continue
            rejected=bank[i,t][1]['stop']=='direct_rejected'
            cost[j,n]+=100*int(rejected!=(k!=3))
    idx,match=linear_sum_assignment(cost)
    cases=[]
    for j,n in zip(idx,match):
        i,k=slots[j];t=trajs[n];p,d=bank[i,t];rec=d['record'];ch=command(rec['trajectory_path'])
        assert ch not in exclude and sha(rec['true_model']) not in models
        cases.append(dict(case=rec['case'],archive=str(p.with_suffix('.npz')),archive_sha=sha(p.with_suffix('.npz')),
                          command_sha=ch,model_sha=sha(rec['true_model']),archive_stop=d['stop'],
                          start=max(0,d['accepted']-[7,31,63,31][k]),accepted=d['accepted']))
    assert len(cases)==32==len({r['command_sha'] for r in cases})
    dump(OUT/'protocol.json',dict(cases=cases,source_sha=sha(__file__),horizons=HORIZONS,max_distance=.100001,
         seeds=SEEDS,rule='Both first actions accepted; one subsequently rejected at t>=2 and other accepts through t+7 (8 additional accepted actions relative to failed) or reaches end. Max one primary pair per case per seed. Fixed start never chosen by these actors or their outcomes. Pre-refusal offsets and archive-near-failure probes separate. On-policy anchored pairs only.',
         sufficient='Exploratory decision threshold >=12 distinct cases on >=4 installations; stable frequent error requires > half unequivocally reversed in both seeds. Report all counts and ties.',
         priority='fixed first, then prefix, then archive; within a state select largest accepted step gap then fixed direction order, never Q.',
         later='Fixed-start cohort only for comparison of first divergence at horizons 8,32,64,128,192. Multiple frames of an event and two seeds of same case do not add independent cases.'))
    print(len(cases),flush=True)


def actor_only(seed):
    path=ROOT/f'seed_{seed}/SAC_40000.pt'
    assert sha(path)==read(REPLAY/'manifest.json')['checkpoints'][str(path)]
    params=torch.load(path,map_location='cpu',weights_only=True)['actor']
    model=GaussianActor(np.zeros(128),np.ones(128)).cuda().eval()
    model.load_state_dict(params)
    return model.requires_grad_(False)


class Case:
    def __init__(self,rec,actor):
        self.env=make_env(rec);self.geo=LocalGeometry(rec['true_model']);self.actor=actor
        self.length=2*(len(self.env._traj['x'])-1)

    def action(self,obs):
        return self.actor(torch.as_tensor(obs,device='cuda',dtype=torch.float32)).cpu().numpy()

    def rollout(self,state,first,cap,history=False):
        obs=unpack_state(self.env,state)
        path=[];rewards=0.;stop='cap';good=0
        for t in range(1,cap+1):
            if history:path.append(pack_state(self.env))
            a=first if t==1 else self.action(obs)
            obs,r,done,info,ok=single_step(self.env,self.geo,a)
            rewards+=.999**(t-1)*r
            good+=int(ok)
            if done:
                stop=info['termination']
                break
        return dict(action=first.tolist(),accepted=good,steps=t,stop=stop,ret=rewards),path

    def probe(self,s,stage,cap,ref=None):
        obs=unpack_state(self.env,s);a=self.action(obs)
        if ref is None:ref,_=self.rollout(s,a,cap)
        candidates=[ref];pairs=[]
        for d in DIRECTIONS:
            b=np.clip(a+.1*d,-1,1).astype(np.float32)
            if np.linalg.norm(a-b)<1e-5:continue
            row,_=self.rollout(s,b,cap)
            candidates.append(row)
            pair=qualified(ref,row)
            if pair:pairs.append((pair['gap'],len(candidates)-1,pair))
        selected=None
        if pairs:
            _,i,pair=max(pairs,key=lambda z:(z[0],-z[1]))
            selected=dict(index=i,**pair)
        return dict(stage=stage,step=int(round(s[0]*self.env.traj_dt/self.env.dt))+1,
                    state=s.tolist(),feat=feature(obs,self.geo,self.length).tolist(),cap=cap,branches=candidates,selected=selected)


def qualified(x,y):
    if min(x['accepted'],y['accepted'])<1:return None
    if x['accepted']==y['accepted'] and x['stop']!='end' and y['stop']!='end':return None
    good,bad=(x,y) if x['accepted']>=y['accepted'] else (y,x)
    if bad['stop']!='direct_rejected' or good['accepted']<bad['steps']:return None
    gap=good['accepted']-bad['accepted']
    if gap<8 and good['stop']!='end':return None
    return dict(winner='base' if good is x else 'alternative',failure_step=bad['steps'],gap=gap)


@torch.inference_mode()
def run(seed,shard,shards):
    require_memory_limit();install_guards();torch.set_num_threads(1)
    cases=read(OUT/'protocol.json')['cases']
    actor=actor_only(seed);before=fingerprint(actor)
    for rec in cases[shard::shards]:
        file=OUT/f"{seed}_{rec['case'].replace('/','__')}.json"
        if file.exists():continue
        source=Path(rec['archive'])
        assert sha(source)==rec['archive_sha']
        case=Case(read(source.with_suffix('.json'))['record'],actor)
        with np.load(source) as z:states=z['states'][:rec['accepted']+1]
        try:
            s=states[rec['start']]
            a=case.action(unpack_state(case.env,s))
            base,path=case.rollout(s,a,H,True)
            probes=[case.probe(s,'fixed',H,base)]
            if probes[0]['selected'] is None:
                if base['stop']=='direct_rejected':
                    for lag in (64,32,16,8,4,2):
                        j=len(path)-lag
                        if j<=0:continue
                        probes.append(case.probe(path[j],'prefix',min(H,lag+32)))
                        if probes[-1]['selected']:break
                if not any(p['selected'] for p in probes):
                    for lookback in (2,8,0):
                        j=max(0,rec['accepted']-lookback)
                        if j==rec['start']:continue
                        probes.append(case.probe(states[j],'archive',32))
                        if probes[-1]['selected']:break
            assert fingerprint(actor)==before
            dump(file,dict(case=rec['case'],seed=seed,actor=before,probes=probes))
            print(seed,rec['case'],[p['stage'] for p in probes if p['selected']],flush=True)
        finally:
            case.env.close()


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--seed',type=int);p.add_argument('--shard',type=int,default=0);p.add_argument('--shards',type=int,default=4)
    args=p.parse_args()
    if args.seed is None:protocol()
    else:run(args.seed,args.shard,args.shards)
