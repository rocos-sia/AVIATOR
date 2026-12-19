"""Offline reachability probe: sustained bounded actions near 60k refusal."""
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
from tools.gfr3_sac import GaussianActor
from tools.gfr4_common import require_memory_limit
from tools.gfr11_critic_repair import single_step
from tools.gfr14_prepare_critic_data import read_npz
from tools.gfr17_joint_margin_data import records

HORIZON=96
PREFIX=48
OFFSET=36
RESIDUALS=np.array([[0.,0.],*[(.55*np.cos(t*np.pi/4),.55*np.sin(t*np.pi/4)) for t in range(8)]],np.float32)


def simulate(env,audit,actor,device,state,residual):
    obs=unpack_state(env,state)
    accepted=0
    termination='capped'
    min_clearance=np.inf
    min_joint=np.inf
    for t in range(HORIZON):
        with torch.no_grad():
            mean,_=actor.sample(torch.as_tensor(obs,device=device)[None],True)
        action=mean[0].cpu().numpy()
        action=np.clip(action+(residual if t<PREFIX else 0.),-1,1).astype(np.float32)
        obs,_,done,info,passed=single_step(env,audit,action)
        if passed:
            accepted+=1
            candidate=env._last_direct_candidate
            min_clearance=min(min_clearance,candidate['d_swept_m'])
            min_joint=min(min_joint,candidate['joint_limit_margin_rad'])
        if done:
            termination=info['termination']
            break
    return dict(outcome=termination,accepted=accepted,
        min_clearance_m=float(min_clearance) if np.isfinite(min_clearance) else None,
        min_joint_rad=float(min_joint) if np.isfinite(min_joint) else None,
        residual=residual.tolist())


def main(a):
    require_memory_limit()
    a.output.mkdir(parents=True,exist_ok=False)
    install_guards()
    device=cuda_device()
    ck=torch.load(a.artifacts/'bc/sac_060000.pt',map_location=device,weights_only=True)
    actor=GaussianActor(np.zeros(128),np.ones(128)).to(device)
    actor.load_state_dict(ck['actor'])
    actor.eval().requires_grad_(False)
    del ck
    repository=records(a)
    frozen={str(p):sha(p) for p in [a.artifacts/'bc/sac_060000.pt',Path(__file__)]}
    baseline=a.repair/'baseline'
    cases=[r for r in json.loads((baseline/'episodes.json').read_text()) if r['termination']=='direct_rejected']
    dump(a.output/'protocol.json',dict(cases=len(cases),horizon=HORIZON,prefix=PREFIX,
        preset_directions=RESIDUALS.tolist(),offset_from_old_rejection=OFFSET,
        estimand='Offline reachability with changed continuation policy. Not a Q target for frozen 60k.',
        actor_updates=0,exact_audit=True))
    output=[]
    for row in cases:
        case=row['case']; record=repository[case]
        path=baseline/(case.replace('/','__')+'.npz')
        frozen[str(path)]=sha(path)
        data=read_npz(path,('states','observations'))
        start=max(0,len(data['states'])-1-OFFSET)
        state=data['states'][start]
        env=make_env(record)
        audit=CollisionChecker(record['true_model'])
        try:
            np.testing.assert_allclose(unpack_state(env,state),data['observations'][start],atol=1e-5,rtol=0)
            out=[simulate(env,audit,actor,device,state,direction) for direction in RESIDUALS]
            assert out[0]['outcome']=='direct_rejected' and out[0]['accepted']==row['steps']-start-1, (case,start,out[0])
        finally:
            env.close()
            del env,audit
            gc.collect()
        output.append(dict(case=case,frame=start,baseline=out[0],alternatives=out[1:]))
        dump(a.output/'cases.json',output)
        print(json.dumps(dict(case=case,done=len(output),cases=len(cases),baseline=out[0]['accepted'],
            best=max(z['accepted'] for z in out[1:]))),flush=True)
    assert all(sha(p)==h for p,h in frozen.items())
    dump(a.output/'status.json',dict(phase='completed',cases=len(output),actor_updates=0))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for name in ('source','coverage','artifacts','repair','output'):
        p.add_argument('--'+name,type=Path,required=True)
    main(p.parse_args())
