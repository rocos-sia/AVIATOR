"""Audit small changes in continuous action along fitted Q gradients."""
import argparse
import gc
import json
from pathlib import Path

import numpy as np
import torch

from tools.audit_static_collision import CollisionChecker
from tools.gfr1_remount_evaluate import dump, sha
from tools.gfr1_train_direct_only import install_guards
from tools.gfr2_teacher import make_env
from tools.gfr2_train_shared_bc import cuda_device
from tools.gfr3_demo_transitions import unpack_state
from tools.gfr3_sac import Critic
from tools.gfr4_common import require_memory_limit
from tools.gfr11_critic_repair import single_step
from tools.gfr14_critic_ablation import augment_datasets
from tools.gfr14_collision_features import action_features
from tools.gfr14_prepare_critic_data import read_npz
from tools.gfr17_joint_margin_data import records
from tools.gfr19_continuation_fit import JointCritic, predict
from tools.gfr20_structured_advantage import ScheduledCritic, append, lengths

EPS=.10


def gradients(a,x,original):
    device=x.device
    frozen=torch.load(a.artifacts/'bc/sac_060000.pt',map_location=device,weights_only=True)
    baseline={}
    for key in ('q1','q2'):
        net=Critic(np.zeros(128),np.ones(128)).to(device)
        net.load_state_dict(frozen[key])
        baseline[key]=net.eval().requires_grad_(False)
    actor_action=original.clone().requires_grad_(True)
    value=predict(baseline,x[:,:128],actor_action).min(0).values
    results={'original_60k':torch.autograd.grad(value.sum(),actor_action)[0].cpu().numpy()}
    for path in sorted(a.fitting.glob('*.pt')):
        ck=torch.load(path,map_location=device,weights_only=True)
        scheduled=ck.get('architecture')=='ScheduledCritic'
        nets={}
        for key in ('q1','q2'):
            net=JointCritic(device)
            if scheduled:
                net=ScheduledCritic(net)
            else:
                net.physics=ck['mode']=='physics_continuation'
            net.load_state_dict(ck['critics'][key])
            nets[key]=net.eval().requires_grad_(False)
        actor_action=original.clone().requires_grad_(True)
        value=predict(nets,x,actor_action).min(0).values
        physics=scheduled or ck['mode']=='physics_continuation'
        results[path.stem]=torch.autograd.grad(value.sum(),actor_action,retain_graph=physics)[0].cpu().numpy()
        if physics:
            # Compare a constrained training direction as a separate
            # diagnostic. The analytic rejection plateau has constant Q.
            wall=action_features(x[:,128:168],actor_action).reshape(-1,8,5)
            wall_slack=torch.minimum(wall[:,:,0],wall[:,:,3]).amin(1)/.01
            c=x[:,168:252].reshape(-1,28,3)
            margin=c[:,:,0]+(c[:,:,1:]*actor_action[:,None,:]).sum(-1)
            joint_slack=(margin.amin(1)+1e-9)/1e-5
            qdot=(margin[:,:14]-x[:,100:114]*np.pi)/.005
            speed_slack=(1.50002-qdot.abs().amax(1))/.005
            slack=torch.minimum(wall_slack,torch.minimum(joint_slack,speed_slack))
            objective=torch.where(slack<0,slack,value)
            results[f'constraint_direction_{path.stem}']=torch.autograd.grad(objective.sum(),actor_action)[0].cpu().numpy()
    return results


def main(a):
    require_memory_limit()
    a.output.mkdir(parents=True,exist_ok=False)
    install_guards()
    device=cuda_device()
    file=a.joint/'data/probe.npz'
    d=read_npz(file)
    frozen={str(p):sha(p) for p in [file,a.joint/'data/probe_metadata.json',
        a.geometry/'geometry_cache.npz',*a.fitting.glob('*.pt'),Path(__file__)]}
    m=json.loads((a.joint/'data/probe_metadata.json').read_text())
    data=augment_datasets({'probe':{'observations':d['observations']}},a.geometry/'geometry_cache.npz')['probe']
    x=np.c_[data['observations'],d['linear'].reshape(-1,84)]
    if a.structured:
        size=lengths(a)
        x=append(x,[size[p['case']] for p in sorted(m,key=lambda p:p['index'])])
    x=torch.as_tensor(x,device=device,dtype=torch.float32)
    nominal=torch.as_tensor(d['actions'],device=device)
    directions=gradients(a,x,nominal)
    by_case=records(a)
    report=[]
    for case in sorted({r['case'] for r in m}):
        r=by_case[case]
        env=make_env(r)
        audit=CollisionChecker(r['true_model'])
        try:
            for p in (p for p in m if p['case']==case):
                i=p['index']
                observation=unpack_state(env,d['states'][i])
                np.testing.assert_allclose(observation,d['observations'][i],atol=1e-5,rtol=0)
                for method,v in directions.items():
                    norm=float(np.linalg.norm(v[i]))
                    for sign in (1,-1):
                        action=d['actions'][i]
                        if norm>1e-10:
                            action=np.clip(action+sign*EPS*v[i]/norm,-1,1).astype(np.float32)
                        unpack_state(env,d['states'][i])
                        _,reward,terminal,info,passed=single_step(env,audit,action)
                        c=env._last_direct_candidate
                        report.append(dict(**p,method=method,sign=sign,gradient_norm=norm,
                            original_pass=bool(d['accepted'][i]),pass_=passed,
                            original_joint_margin=float(d['joint_margin'][i]),joint_margin=c['joint_limit_margin_rad'],
                            d_swept=c['d_swept_m'],action_delta=float(np.linalg.norm(action-d['actions'][i])),
                            reward=reward,terminal=terminal))
        finally:
            env.close()
            del env,audit
            gc.collect()
    results={}
    for method in directions:
        results[method]={}
        for sign in (1,-1):
            rows=[r for r in report if r['method']==method and r['sign']==sign]
            results[method][str(sign)]=dict(zero_gradients=sum(r['gradient_norm']<=1e-10 for r in rows),
                revived=sum(r['pass_'] and not r['original_pass'] for r in rows),
                new_refusals=sum(not r['pass_'] and r['original_pass'] for r in rows))
    assert all(sha(p)==h for p,h in frozen.items())
    dump(a.output/'rows.json',report)
    dump(a.output/'results.json',results)
    dump(a.output/'status.json',dict(phase='done',tested=len(report),actor_updates=0,physical_checks_per_action=1))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for name in ('source','coverage','artifacts','joint','geometry','fitting','output'):
        p.add_argument('--'+name,type=Path,required=True)
    p.add_argument('--structured',action='store_true')
    main(p.parse_args())
