"""Compare identical source-only supervised steps through three two-dimensional action decoders."""
import copy
from pathlib import Path

import numpy as np
import torch
from tools.gfr36_train_transfer import OUT, prev, events, read, dump, feature, actors_action, fingerprint
from tools.gfr28_checkpoint_regression import trial


def extra_cases():
    # One new approaching prefix per additional training installation, selected before policy scoring.
    used={'traj_0014','traj_0018','traj_0011','traj_0000'}
    rows=[]
    for install in ('train_04','train_05','train_06','train_07'):
        paths=sorted(Path('outputs/gfr_braking_collection_20261130').glob(f'{install}__*.npz'))
        for path in paths:
            traj=path.stem.split('__')[1]
            if traj in used: continue
            with np.load(path) as z:
                m=z['r2_margin_mrad'][:int(z['accepted'].sum())+1]
                # Only accepted incoming frames. The minimum is deliberately unconstrained after this window.
                seq=next((i for i in range(4,len(m)) if np.all((m[i-4:i+1]>=0)&(m[i-4:i+1]<=20))
                          and np.all(np.diff(m[i-4:i+1])<0)),None)
                if seq is None: continue
                states=z['states'][seq-4:seq+1].copy()
            rec=read(path.with_suffix('.json'))['record']
            assert Path(rec['trajectory_path']).parent.name=='rl_train'
            env=prev.make_env(rec); geo=prev.LocalGeometry(rec['true_model'])
            try:
                f=np.stack([feature(prev.unpack_state(env,s),geo,2*(len(env._traj['x'])-1)) for s in states])
            finally:
                env.close()
            rows.append((rec,states,f));used.add(traj)
            break
    return rows


def frames(x,a,effect_scale=None):
    right=x[168:252].reshape(28,3)[22,1:].astype(float)
    assert np.linalg.norm(right)>1e-8
    u=right/np.linalg.norm(right)
    perp=np.array([-u[1],u[0]])
    # Orthogonal matrices preserve step lengths. Polar factor gives the closest rotation/reflection
    # to the two normalized covectors. The second physical output refers to local endpoint wall slack.
    wall=x[128:168].reshape(8,5).astype(float)
    active=np.argmin(wall[:,0]+wall[:,1]+wall[:,2:4]@a)
    v=wall[active,2:4]
    r2=np.column_stack((u,perp))
    fallback=np.linalg.norm(v)<1e-8
    if not fallback:
        mat=np.stack([u,v/np.linalg.norm(v)])
        fallback=abs(np.linalg.det(mat))<1e-5
    if fallback:
        physical=r2
    else:
        left,_,right_t=np.linalg.svd(mat)
        physical=(left@right_t).T
    slopes=np.stack((right*1000,v))  # mrad and mm per normalized action unit
    mats={'raw':np.eye(2),'r2':r2,'physical':physical}
    if effect_scale is not None:
        left,sigma,right_t=np.linalg.svd(slopes/effect_scale[:,None])
        inverse=1.04*sigma/(sigma**2+.2**2)
        mats['effect']=right_t.T@np.diag(inverse)@left.T
    return mats,u,fallback,np.linalg.norm(slopes,axis=1)


def audit(env,geo,state,action):
    prev.unpack_state(env,state)
    _,_,_,ok,q,d=trial(env,geo,action.astype(np.float32))
    return dict(ok=ok,r2=float(1000*(env.lookup.joint_upper.ravel()[8]-q[8])),wall=float(1000*(d-env.d_safe)))


def decoded(actor,x,base,matrix):
    delta=actor(x)-base
    return (base+torch.bmm(matrix,delta.unsqueeze(2)).squeeze(2)).clamp(-1,1)


def run(seed,all_cases):
    actor,critics,_=prev.networks(seed)
    hashes=[fingerprint(actor),fingerprint(critics)]
    source=next(z for z in all_cases if z[0]['case'].startswith('train_01/'))
    rec,states,features=source
    env=prev.make_env(rec); geo=prev.LocalGeometry(rec['true_model'])
    anchor=frames(features[0],actors_action(actor,features[0,:128]))[0]['physical']
    effect_scale=np.median([frames(f,actors_action(actor,f[:128]))[3] for f in features],axis=0)
    assert np.all(effect_scale>0)
    xs=[]; targets=[]; matrices={k:[] for k in ('raw','r2','physical','source_fixed','effect')}
    try:
        for s,x in zip(states,features):
            a=actors_action(actor,x[:128]); mats,u,_,_=frames(x,a,effect_scale)
            mats['source_fixed']=anchor
            goal=np.clip(a+.05*u,-1,1).astype(np.float32)
            base=audit(env,geo,s,a); label=audit(env,geo,s,goal)
            if not(base['ok'] and label['ok'] and label['r2']>base['r2']+1e-6): continue
            xs.append(x[:128]);targets.append(goal)
            for k,v in mats.items(): matrices[k].append(v)
    finally:
        env.close()
    assert xs
    x=prev.tensor(np.array(xs)); target=prev.tensor(np.array(targets))
    base=actor(x).detach()
    copies={}; rates={}
    for mode in matrices:
        mat=prev.tensor(np.stack(matrices[mode]))
        model=copy.deepcopy(actor)
        initial=decoded(model,x,base,mat)
        torch.testing.assert_close(initial,base,rtol=0,atol=0)
        loss=(initial-target).square().mean()
        params=tuple(model.parameters())
        gradients=torch.autograd.grad(loss,params,allow_unused=True)
        def assign(scale):
            with torch.no_grad():
                for p,p0,g in zip(params,actor.parameters(),gradients):
                    if g is not None: p.copy_(p0-scale*g)
                return (decoded(model,x,base,mat)-base).norm(dim=1).mean().item()
        if mode=='raw':
            # One common scalar in the comparison. Fit it using source data only.
            hi=.0001
            while assign(hi)<.025:
                hi*=2
                if hi>1e4: raise RuntimeError('Source calibration failed')
            lo=0.
            for _ in range(25):
                mid=(lo+hi)/2
                if assign(mid)<.025: lo=mid
                else: hi=mid
            lr=hi
        move=assign(lr)
        assert move>0
        copies[mode]=model
        rates[mode]=dict(lr=lr,source_move=move,source_fit_loss=float(loss.detach()),
                         new_loss=(decoded(model,x,base,mat)-target).square().mean().item())
    cases={}
    for rec,states,features in all_cases:
        env=prev.make_env(rec);geo=prev.LocalGeometry(rec['true_model'])
        try:
            rows=[]
            for s,f in zip(states,features):
                obs=f[:128]; a=actors_action(actor,obs)
                mats,u,fallback,units=frames(f,a,effect_scale)
                mats['source_fixed']=anchor
                base_result=audit(env,geo,s,a)
                row=dict(step=int(np.rint(f[39]*f[-1]))+1,base=base_result,fallback=bool(fallback),right=u.tolist(),slope_sizes=units.tolist(),decoder=mats['physical'].tolist(),
                         decoder_minus_fixed=float(np.linalg.norm(mats['physical']-anchor)),results={})
                for mode,model in copies.items():
                    act=np.clip(a+mats[mode]@(actors_action(model,obs)-a),-1,1)
                    delta=act-a
                    matched=np.clip(a+.05*delta/max(np.linalg.norm(delta),1e-12),-1,1)
                    def result(v):
                        end=audit(env,geo,s,v)
                        return dict(passed=end['ok'],dr2=end['r2']-base_result['r2'],dwall=end['wall']-base_result['wall'],
                                    wall=end['wall'],move=float(np.linalg.norm(v-a)))
                    row['results'][mode]=dict(actual=result(act),matched=result(matched))
                rows.append(row)
            cases[rec['case']]=rows
        finally:
            env.close()
    assert hashes==[fingerprint(actor),fingerprint(critics)]
    dump(OUT/f'frames_{seed}.json',dict(seed=seed,weights=hashes,fit_states=len(xs),source=source[0]['case'],
                                       rates=rates,cases=cases,source_fixed=anchor.tolist(),effect_scale=effect_scale.tolist(),source_step_per_copy=1,critic_updates=0))
    print(seed,rates,flush=True)


if __name__=='__main__':
    prev.require_memory_limit();prev.install_guards();torch.set_num_threads(1)
    OUT.mkdir(exist_ok=True,parents=True)
    all_cases=events()+extra_cases()
    for seed in (11,23):
        run(seed,all_cases)
