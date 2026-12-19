"""Matched scratch imitation/SAC with persistent same-state teacher handoffs."""
import argparse
import copy
import gc
import json
from pathlib import Path

import numpy as np
import torch
from torch.nn import functional as F

from tools.gfr1_remount_evaluate import dump, sha
from tools.gfr1_train_direct_only import install_guards
from tools.gfr2_teacher import make_env
from tools.gfr2_train_shared_bc import cuda_device
from tools.gfr3_demo_transitions import pack_state, unpack_state
from tools.gfr3_sac import GAMMA, GaussianActor
from tools.gfr3_train_sac_demo import fingerprint
from tools.gfr4_common import require_memory_limit
from tools.gfr11_critic_repair import single_step
from tools.gfr14_collision_features import LocalGeometry
from tools.gfr19_continuation_fit import JointCritic
from tools.gfr20_structured_advantage import ScheduledCritic
from tools.gfr22_recovery_imitation import read, rollout
from tools.gfr27_teacher_preflight import load_examples, query_teacher
from tools.validate_online_lift import analytic_constraint_matrices


def feature(obs, geometry, length, wall_cache=None):
    wall = None if wall_cache is None else wall_cache.get(obs.tobytes())
    if wall is None:
        wall, _ = geometry.extract(obs)
    z = obs.astype(float)
    q = z[4:18]*np.pi
    e, aq, ax = analytic_constraint_matrices(geometry, z[:2]*[1.,.1], q)
    drift = .005*(np.linalg.pinv(aq,rcond=1e-10)@(-2*e-ax@(z[2:4]*[1.,.1])))
    motion = .0075*z[64:92].reshape(14,2)
    joint = np.column_stack((z[100:128]*np.pi+np.r_[drift,-drift],np.r_[motion,-motion]))
    return np.r_[obs,wall,joint.ravel(),length].astype(np.float32)


def training_records(args):
    return read(args.original/'gfr_shared_distill_gpu_20261126/dataset/train.json')['records']


def prepare(args):
    mean,scale,counts=load_examples(args)
    assert counts==read(args.out/'preflight.json')['files']
    records=training_records(args)
    lengths={}
    for rec in records:
        with np.load(rec['trajectory_path']) as f:
            lengths[rec['case']]=2*(len(f['x'])-1)
    brakes=read(args.braking/'index.json')['events']
    brake_map={e['path']:e['case'] for e in brakes}
    by_case={}
    for name in counts:
        f=Path(name)
        case=brake_map.get(name,f.stem.replace('__','/'))
        if name in brake_map:
            rec=read(f.parent.parent/(case.replace('/','__')+'.json'))['record']
            with np.load(rec['trajectory_path']) as z:
                lengths[case]=2*(len(z['x'])-1)
        by_case.setdefault(case.split('/')[0],[]).append((case,f))
    with np.load('outputs/gfr_geometry_critic_gpu_20261127/geometry_cache.npz') as c:
        wall_cache=dict(zip((o.tobytes() for o in c['observations']),c['coefficients']))
    data={k:[] for k in ('obs','act','reward','nxt','term','source')}
    for inst,files in sorted(by_case.items()):
        model=next(r['model'] for r in records if r['case'].startswith(inst+'/'))
        geo=LocalGeometry(model)
        for case,f in files:
            with np.load(f) as z:
                source=2 if str(f) in brake_map else int(f.parent==args.recovery)
                x=z['observations']; a=z['actions']; y=z['rewards']; t=z['terminals']
                if source==2:
                    assert z['accepted'].all()
                    x,n=x[:-1],x[1:]
                else:
                    n=z['next_observations']
                np.testing.assert_array_equal(x[1:],n[:-1])
                seq=np.array([feature(row,geo,lengths[case],wall_cache) for row in (*x,n[-1])])
                for key,v in zip(data,(seq[:-1],a,y.ravel(),seq[1:],t.ravel(),np.full(len(a),source))):
                    data[key].append(v)
        print('prepared demonstrations',inst,flush=True)
        del geo
        gc.collect()
    np.savez_compressed(args.out/'demonstrations.npz',**{k:np.concatenate(v) for k,v in data.items()},mean=mean,scale=scale)
    groups={r['id']:r['case'] for r in read(Path('outputs/gfr_critic_repair_gpu_20261127_r2/data/fit_groups.json'))}
    with np.load('outputs/gfr_joint_margin_gpu_20261127/data/fit.npz') as z:
        ids=np.flatnonzero(z['terminals'])
        cases=[groups[int(i)] for i in z['group'][ids]]
        for c in set(cases)-lengths.keys():
            assert c.startswith('train_') and c.split('/')[1] in ('traj_0003','traj_0006','traj_0007')
            path=Path(records[0]['trajectory_path']).parent/(c.split('/')[1]+'.npz')
            with np.load(path) as d:
                lengths[c]=2*(len(d['x'])-1)
        assert all(c.startswith('train_') for c in cases)
        obs=z['observations'][ids]
        feat=np.column_stack((obs,[wall_cache[o.tobytes()] for o in obs],z['linear'][ids].reshape(len(ids),84),[lengths[c] for c in cases])).astype(np.float32)
        np.savez_compressed(args.out/'terminal_fit.npz',obs=feat,act=z['actions'][ids],reward=z['rewards'][ids])
    dump(args.out/'prepared.json',dict(rows=sum(counts.values()),files=len(counts),terminal_fit=len(ids),
         dynamic_pool='shared within each matched seed; B visits training states',states='actor 128, critic 253',old_parameters_loaded=False))


def arguments():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('phase',choices=('prepare','train'))
    parser.add_argument('--seed',type=int,default=11)
    for key,value in dict(original='/home/sun/Documents/GitHub/AVIATOR/outputs',paired='outputs/gfr_recovery_imitation_gpu_20261130',
        recovery='outputs/gfr_continuation_gpu_20261130/recovery_demonstrations',braking='outputs/gfr_braking_collection_20261130',
        out='outputs/gfr27_scratch_teacher_40k').items():
        parser.add_argument('--'+key,type=Path,default=Path(value))
    return parser.parse_args()


class Bank:
    """Append-only, exact terminal successors. Keep sample sources addressable."""
    def __init__(self,capacity,device):
        self.size=0
        self.rows=[torch.empty((capacity,n),device=device) for n in (253,2,1,253,1)]

    def append(self,x,a,r,n,t):
        index=self.size
        for v,w in zip(self.rows,(x,a,r,n,t)):
            v[index]=torch.as_tensor(w,dtype=torch.float32,device=v.device)
        self.size+=1
        return index

    def draw(self,count):
        ids=torch.randint(self.size,(count,),device=self.rows[0].device)
        return [v[ids] for v in self.rows]


def select(rows,ids,n):
    idx=ids[torch.randint(len(ids),(n,),device=ids.device)]
    return [v[idx] for v in rows]


def combine(parts):
    return [torch.cat(chunk) for chunk in zip(*parts)]


def update_pair(pair,demo,online,fit,anchor_ids,failures):
    A,B,qs,targets,Aopt,Bopt,Qopt,log_alpha,alphaopt=pair
    x,a,r,n,t=combine([demo,online.draw(128)])
    with torch.no_grad():
        nxt,logp=B.sample(n[:,:128])
        y=r+GAMMA*(1-t)*(torch.minimum(targets[0](n,nxt),targets[1](n,nxt))-log_alpha.exp()*logp)
    supervised=[select(fit,indices,32) for indices in anchor_ids]
    if failures:
        inds=np.random.choice(failures,16)
        supervised.append([online.rows[i][inds] for i in (0,1,2)])
    fx,fa,fr=combine(supervised)
    qloss=sum(F.mse_loss(q(x,a),y)+F.mse_loss(q(fx,fa),fr) for q in qs)
    Qopt.zero_grad(set_to_none=True)
    qloss.backward()
    torch.nn.utils.clip_grad_norm_(qs.parameters(),10.,error_if_nonfinite=True)
    Qopt.step()
    dx,da=demo[0][:,:128],demo[1]
    aloss=F.mse_loss(A(dx),da)
    Aopt.zero_grad(set_to_none=True)
    aloss.backward()
    torch.nn.utils.clip_grad_norm_(A.parameters(),1.,error_if_nonfinite=True)
    Aopt.step()
    qs.requires_grad_(False)
    action,logp=B.sample(x[:,:128])
    policy=(log_alpha.exp().detach()*logp-torch.minimum(qs[0](x,action),qs[1](x,action))).mean()
    imitation=F.mse_loss(B(dx),da)
    Bopt.zero_grad(set_to_none=True)
    (policy+imitation).backward()
    torch.nn.utils.clip_grad_norm_(B.parameters(),1.,error_if_nonfinite=True)
    Bopt.step()
    qs.requires_grad_(True)
    alphaopt.zero_grad(set_to_none=True)
    (-(log_alpha*(logp.detach()-4.)).mean()).backward()
    alphaopt.step()
    with torch.no_grad():
        log_alpha.clamp_(np.log(1e-5),np.log(.1))
        for src,dst in zip(qs.parameters(),targets.parameters()):
            dst.lerp_(src,.005)
    return dict(q=float(qloss.detach()),A_bc=float(aloss.detach()),B_bc=float(imitation.detach()),
                policy_loss=float(policy.detach()),alpha=float(log_alpha.exp().detach()))


def init_pair(mean,scale,device,seed,preflight):
    torch.manual_seed(seed)
    b=GaussianActor(mean,scale).to(device)
    a=copy.deepcopy(b)
    assert fingerprint(a)==fingerprint(b)==preflight['matched_random_actor_hash'][str(seed)]
    torch.manual_seed(seed+1000)
    qs=torch.nn.ModuleList([ScheduledCritic(JointCritic(device)).to(device) for _ in range(2)])
    for q in qs:
        q.base.base.mean.copy_(torch.tensor(mean,device=device))
        q.base.base.scale.copy_(torch.tensor(scale,device=device))
    targets=copy.deepcopy(qs).requires_grad_(False)
    alpha=torch.tensor(np.log(.01),dtype=torch.float32,device=device,requires_grad=True)
    opt=torch.optim.Adam
    return (a,b,qs,targets,opt(a.parameters(),lr=1e-4),opt(b.parameters(),lr=1e-4),
            opt(qs.parameters(),lr=3e-4),alpha,opt([alpha],lr=1e-4))


def probe(env,geo,actor,critics,log_alpha,device,state,length,seed):
    # Common continuation noise within each pair. Compare true soft returns only when both terminate.
    x=unpack_state(env,state)
    inp=torch.tensor(feature(x,geo,length),device=device)[None]
    with torch.no_grad():
        first=actor(torch.tensor(x,device=device)).cpu().numpy()
        proposals=[first,np.clip(first+[0.,.15],-1,1),np.clip(first-[0.,.15],-1,1)]
        cases=[]
        for a in proposals:
            a=np.asarray(a,np.float32)
            obs=unpack_state(env,state)
            z=torch.tensor(a,device=device)[None]
            q=float(torch.minimum(critics[0](inp,z),critics[1](inp,z)).item())
            torch.manual_seed(seed)
            ret=0.
            for i in range(32):
                entropy=0.
                if i:
                    v,lp=actor.sample(torch.tensor(obs,device=device)[None])
                    action=v[0].cpu().numpy()
                    entropy=-float(log_alpha.exp()*lp.item())
                else:
                    action=a
                obs,r,done,info,passed=single_step(env,geo,action)
                if i==0:
                    initially_feasible=passed
                ret+=GAMMA**i*(r+entropy)
                if done:
                    break
            cases.append(dict(action=a.tolist(),q=q,first_passed=initially_feasible,soft_return=ret,
                              steps=i+1,terminated=done,stop=info['termination'] if done else 'cap'))
    return cases


def evaluate(args,root,step,pair,records,env,device):
    import time
    a,b,qs,targets,*_=pair
    scores=[]
    with torch.random.fork_rng(devices=[device.index or 0]):
        for idx,rec in enumerate(records):
            env._model_records=[rec]
            assert rec['valid'] and rec['model']==rec['true_model']
            env.reset(seed=11,options={'trajectory_index':0})
            geo=LocalGeometry(rec['true_model'])
            row=dict(case=rec['case'])
            for name,actor in [('A',a),('B',b)]:
                now=time.perf_counter()
                row[name]=rollout(env,geo,actor,device)
                row[name]['audited_wall_s']=time.perf_counter()-now
            if idx in (0,2,4,6):
                with np.load(Path('outputs/gfr_critic_repair_gpu_20261127_r2/baseline')/(rec['case'].replace('/','__')+'.npz')) as d:
                    state=d['states'][min(10,len(d['states'])-1)]
                row['critic_branches']=probe(env,geo,b,qs,pair[7],device,state,2*(len(env._traj['x'])-1),1200+idx)
            scores.append(row)
            del geo
    dump(root/f'eval_{step:05}.json',scores)


def train(args):
    require_memory_limit()
    install_guards()
    device=cuda_device()
    root=args.out/f'seed_{args.seed}'
    root.mkdir(exist_ok=False)
    static_path=args.out/'demonstrations.npz'
    with np.load(static_path) as z:
        pair=init_pair(z['mean'],z['scale'],device,args.seed,read(args.out/'preflight.json'))
        static=[torch.as_tensor(z[k],dtype=torch.float32,device=device).reshape(-1,width)
                for k,width in zip(('obs','act','reward','nxt','term'),(253,2,1,253,1))]
        source=torch.tensor(z['source'],device=device)
        ids=[torch.where(source==i)[0] for i in range(3)]
    with np.load(args.out/'terminal_fit.npz') as z:
        fit=[torch.tensor(z[k],dtype=torch.float32,device=device).reshape(-1,width)
             for k,width in zip(('obs','act','reward'),(253,2,1))]
    # Include the audited goals at the ends of all original teacher trajectories.
    goal=torch.where((static[4].ravel()>0)&(static[2].ravel()>0))[0]
    fit=combine([fit,[static[i][goal] for i in (0,1,2)]])
    anchor_ids=[torch.where(fit[2].ravel()< -9)[0],torch.where(fit[2].ravel()>0)[0]]
    assert all(len(x)>0 for x in anchor_ids)
    torch.manual_seed(args.seed+2000)
    np.random.seed(args.seed+2000)
    online=Bank(40000,device)
    teacher=Bank(40000,device)
    failures=[]
    records=training_records(args)
    dev=read(args.paired/'records.json')
    assert len(records)==len(dev)==16
    order=np.random.default_rng(args.seed).permutation(len(records))
    env=make_env(records[order[0]])
    geo=None
    episode=0
    reset=True
    handback=False
    counters=dict(failures=0,takeovers=0,no_teacher=0,handbacks=0,assisted_ends=0,unassisted_ends=0,teacher_ends=0)
    dump(root/'design.json',dict(seed=args.seed,initial_actor=fingerprint(pair[0]),random_critics=[fingerprint(q) for q in pair[2]],
        supervised_failure_rows=len(anchor_ids[0]),supervised_goal_rows=len(anchor_ids[1]),
        shared_static_demo_rows=[len(x) for x in ids],shared_bc_weight=1,steps_per_seed=40000,
        timepoints=[10000,20000,40000],actor_lr=.0001,critic_lr=.0003,gamma=GAMMA,
        actor_updates='one A and one B update per B student proposal, identical BC rows',
        training_stream='B visits states. Student failure terminal. Teacher direct-accepted branch enters shared demo replay and hands next state to B.',
        critic='random ScheduledCritic twins, true terminal no bootstrap, stratified true failure/goal anchors plus live failures',
        demo_batch='128 per update: 80 static teacher, 16 recovery, 16 braking, 16 live teacher (static teacher until first takeover)',
        q_batch='same 128 demonstration transitions plus 128 actual student transitions',device=torch.cuda.get_device_name()))
    log=(root/'takeovers.jsonl').open('x',buffering=1)
    try:
        for step in range(1,40001):
            if reset:
                rec=records[order[episode%len(order)]]
                env._model_records=[rec]
                obs,_=env.reset(seed=args.seed,options={'trajectory_index':0})
                if geo is None or model!=rec['model']:
                    del geo
                    gc.collect()
                    geo=LocalGeometry(rec['true_model'])
                    model=rec['model']
                length=2*(len(env._traj['x'])-1)
                x=feature(obs,geo,length)
                episode+=1
                reset=False
                assisted=False
            if handback:
                np.testing.assert_array_equal(obs,teacher_obs)
                np.testing.assert_allclose(pack_state(env),teacher_state,rtol=0,atol=1e-10)
                counters['handbacks']+=1
                handback=False
            state=pack_state(env)
            with torch.no_grad():
                act=pair[1].sample(torch.tensor(obs,device=device)[None])[0][0].cpu().numpy()
            nxt,r,done,info,ok=single_step(env,geo,act)
            nx=feature(nxt,geo,length) if not done else np.r_[nxt,x[128:]].astype(np.float32)
            live_id=online.append(x,act,r,nx,done)
            if not ok:
                assert done and r < -9
                failures.append(live_id)
                counters['failures']+=1
                result,diag=query_teacher(env,geo,state,obs,step)
                event=dict(step=step,case=rec['case'],state=state,student_action=act,student_reward=r,student_terminal=done,
                           teacher_checks=diag['evaluations'],intervened=result is not None)
                if result is None:
                    counters['no_teacher']+=1
                    reset=True
                else:
                    ta,teacher_obs,tr,td,teacher_state=result
                    tx=feature(teacher_obs,geo,length) if not td else np.r_[teacher_obs,x[128:]].astype(np.float32)
                    teacher.append(x,ta,tr,tx,td)
                    event.update(teacher_action=ta,teacher_reward=tr,teacher_terminal=td,teacher_state=teacher_state)
                    obs,x=teacher_obs,tx
                    reset=td
                    handback=not td
                    assisted=True
                    counters['takeovers']+=1
                    counters['teacher_ends']+=int(td)
                    counters['assisted_ends']+=int(td)
                log.write(json.dumps(event,default=lambda v:v.tolist())+'\n')
            else:
                reset=done
                if done:
                    counters['assisted_ends' if assisted else 'unassisted_ends']+=1
                obs,x=nxt,nx
            parts=[select(static,idx,n) for idx,n in zip(ids,(80,16,16))]
            parts.append(teacher.draw(16) if teacher.size else select(static,ids[0],16))
            metric=update_pair(pair,combine(parts),online,fit,anchor_ids,failures)
            if step==1 or step%100==0:
                dump(root/'status.json',dict(phase='training',student_steps=step,updates_each=step,episode=episode,**counters,**metric))
            if step in (10000,20000,40000):
                for name,actor in zip(('A','B'),pair):
                    torch.save(dict(state_dict={k:v for k,v in actor.state_dict().items() if not k.startswith('log_std.')}),root/f'{name}_{step:05}.pt')
                torch.save(dict(actor=pair[1].state_dict(),critics=pair[2].state_dict(),target=pair[3].state_dict(),
                                log_alpha=pair[7].detach()),root/f'SAC_{step:05}.pt')
                for label,bank in [('student',online),('teacher',teacher)]:
                    np.savez_compressed(root/f'{label}_{step:05}.npz',**{k:v[:bank.size].cpu().numpy() for k,v in zip(
                        ('obs','act','reward','next_obs','terminal'),bank.rows)})
                dump(root/'status.json',dict(phase='unassisted_evaluation',student_steps=step,updates_each=step,**counters))
                saved=pack_state(env)
                del geo
                geo=None
                evaluate(args,root,step,pair,dev,env,device)
                env._model_records=[rec]
                env.reset(seed=args.seed,options={'trajectory_index':0})
                if not reset:
                    np.testing.assert_allclose(unpack_state(env,saved),obs,rtol=0,atol=1e-6)
                geo=LocalGeometry(rec['true_model'])
        dump(root/'status.json',dict(phase='finished',student_steps=40000,updates_each=40000,**counters))
    finally:
        log.close()
        env.close()


if __name__=='__main__':
    args=arguments()
    require_memory_limit()
    if args.phase=='prepare':
        prepare(args)
    else:
        train(args)
