"""Collect same-state returns near actual 60k boundaries, split by case."""
import argparse
import gc
import json
import multiprocessing as mp
from pathlib import Path

import numpy as np
import torch

from tools.audit_static_collision import CollisionChecker
from tools.gfr1_remount_evaluate import dump, sha
from tools.gfr1_train_direct_only import install_guards
from tools.gfr2_teacher import make_env
from tools.gfr2_train_shared_bc import cuda_device
from tools.gfr3_demo_transitions import pack_state, unpack_state
from tools.gfr3_sac import GAMMA, GaussianActor
from tools.gfr4_common import require_memory_limit
from tools.gfr11_critic_repair import single_step
from tools.gfr14_collision_features import LocalGeometry
from tools.gfr14_prepare_critic_data import read_npz
from tools.gfr17_joint_margin_data import linear_joint_model, records
from tools.gfr18_short_returns import state_jobs

HORIZON = 64
DRAWS = 3
GRID = np.array([(x,y) for x in np.linspace(-1.,1.,5) for y in np.linspace(-1.,1.,5)], np.float32)


def inputs(env, geometry, obs):
    # At a rejected state the environment observation flags change. Only
    # current accepted states are used for bootstrapping.
    state = pack_state(env)
    wall, _ = geometry.extract(obs)
    joint = linear_joint_model(env, state)
    return np.r_[obs, wall, joint.ravel()].astype(np.float32)


def propose(env, audit, geometry, state, mean):
    candidates = []
    seen = set()
    previous = state[45:47]/env.r_max
    perturb = np.array([[-.2,0],[.2,0],[0,-.2],[0,.2]],np.float32)
    proposals = np.vstack((mean, previous, mean+perturb, GRID))
    for candidate in np.clip(proposals,-1,1).astype(np.float32):
        key = candidate.tobytes()
        if key in seen:
            continue
        seen.add(key)
        unpack_state(env,state)
        nxt,reward,done,_,passed = single_step(env,audit,candidate)
        if not passed or done:
            continue
        trial = env._last_direct_candidate
        candidates.append(dict(action=candidate, next_obs=nxt, reward=reward, state=pack_state(env),
            joint=trial['joint_limit_margin_rad'], wall=trial['d_actual_m'],
            distance=float(np.linalg.norm(candidate-mean))))
    if len(candidates)<2:
        return []
    nearest = min(range(len(candidates)),key=lambda i:candidates[i]['distance'])
    other = [i for i in range(len(candidates)) if i!=nearest]
    joint = max(other,key=lambda i:(candidates[i]['joint'],-candidates[i]['distance']))
    wall = max(other,key=lambda i:(candidates[i]['wall'],-candidates[i]['distance']))
    selected = list(dict.fromkeys((nearest,joint,wall)))
    result = [candidates[i] for i in selected]
    for c in result:
        nxt = unpack_state(env,c['state'])
        np.testing.assert_allclose(nxt,c['next_obs'],atol=1e-5,rtol=0.)
        c['next_input'] = inputs(env,geometry,nxt)
    return result


def trace(env, audit, geometry, actor, alpha, device, c, seed):
    obs = unpack_state(env,c['state'])
    torch.manual_seed(seed)
    total = float(c['reward'])
    reached_terminal = False
    outcome = 'capped'
    for t in range(1,HORIZON):
        with torch.no_grad():
            action,logp = actor.sample(torch.as_tensor(obs,device=device)[None])
        obs,reward,terminal,details,passed = single_step(env,audit,action[0].cpu().numpy())
        total += (GAMMA**t)*(reward-alpha*float(logp.item()))
        if terminal:
            reached_terminal = True
            outcome = 'success' if passed and details['termination']=='end' else 'failure'
            assert (outcome=='success')==passed
            break
    # Use a finite placeholder when the bootstrap factor is zero; retain true
    # final state on capped trajectories so later n-step TD can be compared.
    future = np.zeros_like(c['next_input']) if reached_terminal else inputs(env,geometry,obs)
    return dict(soft_prefix=total,length=t+1,outcome=outcome,future=future,
        discount=0. if reached_terminal else GAMMA**(t+1))


def package_case(a, record, items, case_id, path):
    install_guards()
    device = cuda_device()
    checkpoint = torch.load(a.artifacts/'bc/sac_060000.pt',map_location=device,weights_only=True)
    actor = GaussianActor(np.zeros(128),np.ones(128)).to(device)
    actor.load_state_dict(checkpoint['actor'])
    actor.eval().requires_grad_(False)
    alpha = float(checkpoint['log_alpha'].exp())
    del checkpoint
    env = make_env(record)
    audit = CollisionChecker(record['true_model'])
    geometry = LocalGeometry(record.get('estimated_model',record['model']))
    rows = []
    skipped = []
    try:
        for k,item in enumerate(items):
            state = item['state']
            obs = unpack_state(env,state)
            np.testing.assert_allclose(obs,item['obs'],atol=1e-5,rtol=0.)
            current = inputs(env,geometry,obs)
            with torch.no_grad():
                mean,_ = actor.sample(torch.as_tensor(obs,device=device)[None],deterministic=True)
            candidates = propose(env,audit,geometry,state,mean[0].cpu().numpy())
            if not candidates:
                skipped.append(dict(frame=item['frame'],split=item['split'],reason='fewer than two distinct passing nonterminal actions'))
            for j,c in enumerate(candidates):
                for draw in range(DRAWS):
                    sampled = trace(env,audit,geometry,actor,alpha,device,c,610000+case_id*1000+k*10+draw)
                    rows.append(dict(split=item['split'],frame=item['frame'],group=item['group'],branch=j,draw=draw,
                        obs=current,action=c['action'],first_reward=c['reward'],next_obs=c['next_input'],
                        joint=c['joint'],wall=c['wall'],**sampled))
    finally:
        env.close()
        del env,audit,geometry
        gc.collect()
    payload = {name:np.asarray([row[name] for row in rows]) for name in rows[0]} if rows else {}
    tmp = path.with_suffix('.tmp.npz')
    np.savez_compressed(tmp,**payload)
    tmp.replace(path)
    result=dict(case=record['case'],planned_states=len(items),states=len(items)-len(skipped),
        samples=len(rows),skipped=skipped, outcomes={kind:sum(r['outcome']==kind for r in rows)
            for kind in ('success','failure','capped')})
    dump(path.with_suffix('.json'),result)
    return result


def case_job(args):
    return package_case(*args)


def data_plan(a):
    baseline = a.repair/'baseline'
    jobs = {}
    paths = [baseline/'episodes.json']
    for case_idx,row in enumerate(json.loads((baseline/'episodes.json').read_text())):
        case = row['case']
        path = baseline/(case.replace('/','__')+'.npz')
        paths.append(path)
        snap=read_npz(path,('states','observations'))
        final=len(snap['states'])-1
        failed=row['termination']=='direct_rejected'
        offsets = (0,3,12,36) if failed else (8,32)
        indices=sorted({max(0,final-d) for d in offsets})
        split='fit' if case.startswith('train_') else 'development'
        jobs[case]=[dict(split=split,frame=i,group=case_idx*100+j,
                         state=snap['states'][i],obs=snap['observations'][i]) for j,i in enumerate(indices)]
    prior, extra = state_jobs(a)
    paths.extend(extra)
    for case, group in prior.items():
        viable = [g for g in group if g['split']=='fresh_test']
        if not viable:
            continue
        # Time-stratified sample independent of the previous branch outcomes.
        order = sorted(viable,key=lambda g:g['frame'])
        ix = np.unique(np.linspace(0,len(order)-1,5,dtype=int))
        jobs[case] = [dict(order[i],split='new_trajectory') for i in ix]
    return jobs,paths


def main(a):
    require_memory_limit()
    a.output.mkdir(parents=True,exist_ok=True)
    shard=a.output/'cases'
    shard.mkdir(exist_ok=True)
    plan,inputs_ = data_plan(a)
    manifest = records(a)
    hashes={str(p):sha(p) for p in {*inputs_,a.artifacts/'bc/sac_060000.pt',Path(__file__),
        a.source/'dataset/train.json',a.source/'dataset/development.json',a.coverage/'new_records.json'}}
    protocol=dict(hashes=hashes,horizon=HORIZON,draws=DRAWS,plan={k:[
        {q:r[q] for q in ('split','group','frame')} for r in v] for k,v in sorted(plan.items())},
        candidate_selection='nearest actor action, largest audited joint margin, largest audited swept clearance; duplicate choices merge',
        state_sampling='saved baseline at offsets 0/3/12/36 before refusal or 8/32 before task goal; five evenly spaced states per new trajectory',
        training='train baseline cases only; new trajectories and development installations are evaluation',
        return_semantics='first action fixed; SAC entropy starts at t=1. True termination gets zero tail; capped paths retain current-state tail features.',
        actor_updates=0,critic_updates=0)
    prior=a.output/'protocol.json'
    if prior.exists():
        assert json.loads(prior.read_text())==protocol
    else:
        dump(prior,protocol)
    jobs=[]; results=[]
    for i,(case,items) in enumerate(sorted(plan.items())):
        target=shard/(case.replace('/','__')+'.npz')
        if target.exists() and target.with_suffix('.json').exists():
            results.append(json.loads(target.with_suffix('.json').read_text()))
        else:
            jobs.append((a,manifest[case],items,i,target))
    with mp.get_context('spawn').Pool(a.workers,maxtasksperchild=1) as pool:
        for r in pool.imap_unordered(case_job,jobs,chunksize=1):
            results.append(r)
            status=dict(phase='rollouts',cases=len(results),planned=len(plan),
                completed_samples=sum(k['samples'] for k in results),last=r)
            dump(a.output/'status.json',status)
            print(json.dumps(status),flush=True)
    assert len(results)==len(plan) and all(sha(p)==h for p,h in hashes.items())
    dump(a.output/'cases.json',sorted(results,key=lambda r:r['case']))
    dump(a.output/'status.json',dict(phase='data_ready',cases=len(results),
        samples=sum(k['samples'] for k in results),states=sum(k['states'] for k in results),
        skipped=sum(len(k['skipped']) for k in results),actor_updates=0,critic_updates=0))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ('source','coverage','geometry','joint','repair','artifacts','output'):
        parser.add_argument('--'+name,type=Path,required=True)
    parser.add_argument('--workers',type=int,default=2)
    main(parser.parse_args())
