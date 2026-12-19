"""Equal-budget frozen-actor TD repair, with a single switch for paired return supervision."""
import argparse
import copy
import hashlib
from pathlib import Path
import numpy as np
import torch
from torch.nn import functional as F
from tools.gfr38_collect_pairs import OUT,BLIND,ROOT,read,dump,sha,command,fingerprint,STEPS,LR
from tools import gfr29_actor_critic_gradients as prev
from tools.gfr30_segment_gradient import static_cases

NAMES=('td','td_pair')

def tensor(v):
    return torch.as_tensor(v,device='cuda',dtype=torch.float32)


def load_pairs(seed,protocol):
    pairs=[];hashes={}
    for c in protocol['cases']:
        file=OUT/f"s{seed}_{c['case'].replace('/','__')}.json"
        data=read(file);assert data['command']==c['command'] and data['case']==c['case'] and data['seed']==seed
        assert data['command'] not in protocol['blocked_commands']
        hashes[str(file)]=sha(file)
        for p in data['pairs']:
            a,b=p['outcomes']
            assert min(a['accepted'],b['accepted'])>0 and np.linalg.norm(np.subtract(a['action'],b['action']))<=.100002
            pairs.append((data['case'],p))
    assert pairs
    x=tensor(np.array([p['x'] for _,p in pairs]))
    out=[x[:,None,:].expand(-1,2,-1)]
    for key,width in [('action',2),('reward',1),('nxt',253),('terminal',1)]:
        out.append(tensor(np.array([[b[key] for b in p['outcomes']] for _,p in pairs])).reshape(len(pairs),2,width))
    delta=tensor([p['outcomes'][0]['ret']-p['outcomes'][1]['ret'] for _,p in pairs])
    ids=np.digitize(abs(delta.cpu().numpy()),[.001,1.])
    groups=[np.flatnonzero(ids==i) for i in range(3)]
    summary=dict(pairs=len(pairs),n_cases=len({c for c,p in pairs}),strata=[len(g) for g in groups],
                 cases_per_stratum=[len({pairs[i][0] for i in g}) for g in groups],
                 close_to_actor=sum(p['family']=='near' for _,p in pairs),files=hashes)
    return out,delta,groups,summary


def dataset(path,keys):
    with np.load(path) as z:
        return [tensor(z[k]).reshape(-1,w) for k,w in zip(keys,(253,2,1,253,1))]


def replay(seed,proto):
    blocked=set(proto['blocked_commands'])
    train=read(Path('/home/sun/Documents/GitHub/AVIATOR/outputs/gfr_shared_distill_gpu_20261126/dataset/train.json'))['records']
    folder=Path(train[0]['trajectory_path']).parent
    # All online student and hand-back data originate from these original 16 cases.
    assert all(command(r['trajectory_path']) not in blocked for r in train)
    root=ROOT/f'seed_{seed}'
    static_file=ROOT/'demonstrations.npz'
    static=dataset(static_file,('obs','act','reward','nxt','term'))
    with np.load(static_file) as z: source=z['source']
    _,paths=static_cases(static[0].cpu().numpy(),static[1].cpu().numpy())
    allow=np.ones(len(paths),dtype=bool);excluded={}
    for f in np.unique(paths):
        traj=Path(f).stem.split('__')[1].split('_step')[0]
        if command(folder/(traj+'.npz')) in blocked:
            mask=(paths==f);allow[mask]=False;excluded[f]=int(mask.sum())
    ids=[np.flatnonzero(allow&(source==i)) for i in range(3)]
    keys=('obs','act','reward','next_obs','terminal')
    student=dataset(root/'student_40000.npz',keys)
    live=dataset(root/'teacher_40000.npz',keys)
    # Trace the terminal anchor pool back to its exact labelled training rows.
    tags={r['id']:r['case'] for r in read(Path('outputs/gfr_critic_repair_gpu_20261127_r2/data/fit_groups.json'))}
    with np.load('outputs/gfr_joint_margin_gpu_20261127/data/fit.npz') as z,np.load(ROOT/'terminal_fit.npz') as f:
        sel=np.flatnonzero(z['terminals']);cases={tags[int(g)] for g in z['group'][sel]}
        assert all(command(folder/(c.split('/')[1]+'.npz')) not in blocked for c in cases)
        np.testing.assert_array_equal(f['obs'][:,:128],z['observations'][sel])
        np.testing.assert_array_equal(f['act'],z['actions'][sel]);np.testing.assert_array_equal(f['reward'].ravel(),z['rewards'][sel].ravel())
        fit=[tensor(f[k]).reshape(-1,w) for k,w in [('obs',253),('act',2),('reward',1)]]
    goals=np.flatnonzero(allow&(static[4].ravel().cpu().numpy()>0)&(static[2].ravel().cpu().numpy()>0))
    fit=[torch.cat([t,s[goals]]) for t,s in zip(fit,static[:3])]
    fr=fit[2].cpu().numpy().ravel()
    fail=np.flatnonzero(student[2].cpu().numpy().ravel() < -9)
    return static,student,live,fit,ids,fail,np.flatnonzero(fr < -9),np.flatnonzero(fr>0),excluded


@torch.no_grad()
def fit_stats(q,pairs,delta,groups):
    x,a=pairs[:2]
    val=prev.qvalue(q,x.reshape(-1,253),a.reshape(-1,2)).reshape(-1,2)
    diff=val[:,0]-val[:,1]
    return [dict(n=len(ids),mae=float((diff[ids]-delta[ids]).abs().mean()),sign_correct=int(((diff[ids]*delta[ids])>0).sum()))
            if len(ids) else dict(n=0) for ids in groups]


def run(seed):
    prev.require_memory_limit();torch.set_num_threads(1)
    proto=read(OUT/'protocol.json')
    assert proto['steps']==STEPS and proto['lr']==LR
    pair,delta,strata,info=load_pairs(seed,proto)
    static,student,live,fit,ids,fail,neg,pos,excluded=replay(seed,proto)
    actor,initial,alpha=prev.networks(seed)
    actor.requires_grad_(False);before=fingerprint(actor)
    weights=ROOT/f'seed_{seed}/SAC_40000.pt'
    original=sha(weights)
    ck=torch.load(weights,map_location='cuda',weights_only=True)
    tgt=copy.deepcopy(initial);tgt.load_state_dict(ck['target'])
    nets=[copy.deepcopy(initial).requires_grad_(True).train() for _ in NAMES]
    targets=[copy.deepcopy(tgt) for _ in NAMES]
    assert fingerprint(nets[0])==fingerprint(nets[1])==fingerprint(initial)
    opts=[torch.optim.Adam(q.parameters(),lr=LR) for q in nets]
    rng=np.random.default_rng(383300+seed);torch.manual_seed(388000+seed)
    groups=[g for g in strata if len(g)]
    trace=hashlib.sha256();losses=[];hist=np.zeros(3,int)
    indices=np.digitize(abs(delta.cpu().numpy()),[.001,1.])
    for step in range(STEPS):
        selected=np.concatenate([rng.choice(g,16//len(groups)+int((i-step)%len(groups)<16%len(groups)))
                                 for i,g in enumerate(groups)])
        assert len(selected)==16
        hist+=np.bincount(indices[selected],minlength=3)
        si=np.concatenate([rng.choice(g,n) for g,n in zip(ids,(80,16,16))])
        li=rng.integers(len(live[0]),size=16);oi=rng.integers(len(student[0]),size=96)
        anchors=np.r_[rng.choice(neg,32),rng.choice(pos,32)];bad=rng.choice(fail,16)
        for ids_step in (selected,si,li,oi,anchors,bad):trace.update(ids_step.astype('<i8').tobytes())
        x,a,r,n,t=[torch.cat([s[si],v[li],o[oi],p[selected].reshape(-1,p.shape[-1])])
                   for s,v,o,p in zip(static,live,student,pair)]
        fx,fa,fr=[torch.cat([f[anchors],o[bad]]) for f,o in zip(fit,student)]
        with torch.no_grad():
            nxt,lp=actor.sample(n[:,:128]);trace.update(nxt.cpu().numpy().tobytes())
        line=[]
        for i,(qs,target,opt) in enumerate(zip(nets,targets,opts)):
            with torch.no_grad():y=r+.999*(1-t)*(prev.qvalue(target,n,nxt)-alpha*lp)
            total=0.;pair_loss=0.
            for q in qs:
                predicted=q(x,a)
                total=total+F.mse_loss(predicted,y)+F.mse_loss(q(fx,fa),fr)
                values=predicted[-32:].reshape(16,2)
                pair_loss=pair_loss+F.smooth_l1_loss(values[:,0]-values[:,1],delta[selected],beta=1.)
            loss=total+i*pair_loss
            opt.zero_grad(set_to_none=True);loss.backward()
            torch.nn.utils.clip_grad_norm_(qs.parameters(),10.,error_if_nonfinite=True);opt.step()
            with torch.no_grad():
                for src,dst in zip(qs.parameters(),target.parameters()):dst.lerp_(src,.005)
            line.append([total.item(),pair_loss.item()])
        losses.append(line)
    checkpoints={}
    for name,qs in zip(NAMES,nets):
        path=OUT/f'critic_{seed}_{name}.pt'
        tmp=path.with_suffix('.tmp');torch.save(qs.state_dict(),tmp);tmp.replace(path);checkpoints[name]=sha(path)
    assert fingerprint(actor)==before and sha(weights)==original
    dump(OUT/f'fit_{seed}.json',dict(seed=seed,steps=STEPS,lr=LR,protocol=sha(OUT/'protocol.json'),initial_critic=fingerprint(initial),
         actor=before,checkpoint=original,outputs=checkpoints,paired_data=info,hist=hist.tolist(),excluded_replay=excluded,
         tape_sha256=trace.hexdigest(),train_probe={k:fit_stats(q,pair,delta,strata) for k,q in zip(('original',*NAMES),(initial,*nets))},
         final_losses=np.mean(losses[-32:],axis=0).tolist(),actor_updates=0,device=torch.cuda.get_device_name()))

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('seed',type=int);args=p.parse_args();run(args.seed)
