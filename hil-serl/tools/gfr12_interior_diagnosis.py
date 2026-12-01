"""J5-0: frozen J4-A boundary diagnostics and one-action counterfactuals.

Directional crossings and sampled disks are estimates, never continuous-set
certificates. No neural training, data aggregation or acceptance-rule changes.
"""
import argparse
import json
from pathlib import Path
import time
import traceback

import mujoco
import numpy as np
import torch

from tools.gfr7_n0_qualify import FrozenActor
from tools.gfr7_n0i_feasibility import assess,trajectory
from tools.gfr2_teacher import make_env
from tools.gfr3_demo_transitions import pack_state,unpack_state
from tools.gfr1_train_direct_only import install_guards
from tools.gfr1_clearance_variants import pair_distances
from tools.gfr1_remount_evaluate import ROOT,dump,sha
from tools.audit_static_collision import CollisionChecker
from tools.gfr4_common import require_memory_limit

DELTA=.05


class Oracle:
    def __init__(self,env,state,callback):
        self.env=env;self.state=np.asarray(state).copy();self.cache={};self.callback=callback
        unpack_state(env,state)
    def ask(self,action):
        np.testing.assert_array_equal(pack_state(self.env),self.state)
        r=np.asarray(action,np.float32)
        assert r.shape==(2,) and np.isfinite(r).all() and np.max(np.abs(r))<=1
        key=r.tobytes()
        if key not in self.cache:
            self.cache[key]=assess(self.env,r)
            if len(self.cache)%100==0:self.callback(len(self.cache))
        return self.cache[key]


def ray_crossings(oracle,action,angles):
    r=np.asarray(action,float);inside=oracle.ask(r)['feasible'];rows=[]
    for theta in angles:
        direction=np.array([np.cos(theta),np.sin(theta)])
        limits=[((1-r[j]) if direction[j]>0 else (-1-r[j]))/direction[j]
                for j in range(2) if abs(direction[j])>1e-12]
        end=max(0.,min(limits));lo=0.;hit=None
        if end<1e-7:continue
        distances=np.unique(np.r_[np.geomspace(min(1e-4,end),end,18),end])
        for distance in distances:
            point=np.clip(r+distance*direction,-1,1)
            if oracle.ask(point)['feasible']!=inside:
                hit=float(distance);break
            lo=float(distance)
        if hit is None:
            rows.append(dict(angle=float(theta),opposite_found=False,max_sampled_distance=end));continue
        hi=hit
        # The bracket has checked opposite endpoint labels. Finite search does
        # not establish monotonicity or exclude unsampled earlier crossings.
        for _ in range(18):
            if hi-lo<=5e-5:break
            middle=(lo+hi)/2
            if oracle.ask(np.clip(r+middle*direction,-1,1))['feasible']==inside:lo=middle
            else:hi=middle
        same=np.clip(r+lo*direction,-1,1).astype(np.float32)
        opposite=np.clip(r+hi*direction,-1,1).astype(np.float32)
        assert oracle.ask(same)['feasible']==inside and oracle.ask(opposite)['feasible']!=inside
        rows.append(dict(angle=float(theta),opposite_found=True,same_distance=lo,opposite_distance=hi,
            same_action=same.tolist(),opposite_action=opposite.tolist()))
    hits=[row for row in rows if row['opposite_found']]
    best=min(hits,key=lambda row:row['opposite_distance']) if hits else None
    return dict(center_action=r.tolist(),center_feasible=inside,rays=rows,nearest_found=best,
        signed_distance_estimate=None if best is None else (1 if inside else -1)*best['opposite_distance'],
        meaning='Distance to a sampled opposite-label witness is an upper bound on distance to the opposite set, not a certified robust radius')


def boundary(oracle,action,refine=False):
    coarse=ray_crossings(oracle,action,np.arange(16)*2*np.pi/16)
    if not refine:return coarse
    fine=ray_crossings(oracle,action,np.arange(32)*2*np.pi/32)
    if fine['nearest_found'] is not None:
        theta=fine['nearest_found']['angle']
        extra=ray_crossings(oracle,action,theta+np.linspace(-np.pi/32,np.pi/32,9))
        hits=[x for x in (fine['nearest_found'],extra['nearest_found']) if x is not None]
        best=min(hits,key=lambda r:r['opposite_distance'])
        fine['nearest_found']=best
        fine['signed_distance_estimate']=(1 if fine['center_feasible'] else -1)*best['opposite_distance']
        fine['local_angular_refinement']=extra
    fine['coarse_signed_distance_estimate']=coarse['signed_distance_estimate']
    fine['coarse_rays']=coarse['rays']
    return fine


def disk_check(oracle,center,independent=False):
    center=np.asarray(center,float)
    if independent:
        offsets=[np.zeros(2)]+[radius*np.array([np.cos(t),np.sin(t)])
            for radius in (.0125,.025,.0375,.05)
            for t in np.arange(32)*2*np.pi/32+np.pi/64]
    else:
        offsets=[DELTA*np.array([x,y]) for x in np.linspace(-1,1,9) for y in np.linspace(-1,1,9)
                 if x*x+y*y<=1+1e-12]
    tested=0;excluded=0;failure=None
    for offset in offsets:
        point=center+offset
        if np.any(point < -1-1e-12) or np.any(point>1+1e-12):excluded+=1;continue
        point=np.clip(point,-1,1)
        tested+=1
        if not oracle.ask(point)['feasible']:
            failure=point.tolist();break
    return dict(passed=failure is None,tested=tested,outside_U_skipped=excluded,
                first_rejected=failure,delta=DELTA,continuous_certificate=False)


def robust_choice(oracle,raw,nearest,existing):
    raw=np.asarray(raw,float);proposals=[]
    if nearest['nearest_found'] is not None:
        direction=np.asarray(nearest['nearest_found']['opposite_action'])-raw
        direction/=max(np.linalg.norm(direction),1e-12)
        crossing=nearest['nearest_found']['opposite_distance']
        for factor in (1.,1.1,1.25,1.5,2.,3.,4.):
            proposals.append(np.clip(raw+(crossing+factor*DELTA)*direction,-1,1))
    proposals.extend(np.asarray(r['action']) for r in existing if r['feasible'])
    unique={np.asarray(p,np.float32).tobytes():np.asarray(p,np.float32) for p in proposals}
    ordered=sorted(unique.values(),key=lambda p:float(np.linalg.norm(p-raw)))[:64]
    trials=[]
    for candidate in ordered:
        if not oracle.ask(candidate)['feasible']:continue
        screen=disk_check(oracle,candidate)
        validation=disk_check(oracle,candidate,True) if screen['passed'] else None
        trials.append(dict(action=candidate.tolist(),distance=float(np.linalg.norm(candidate-raw)),
            screen=screen,validation=validation))
        if validation and validation['passed']:
            return dict(found=True,action=candidate.tolist(),trials=trials,
                scope='nearest passing action among bounded constructed candidates; finite disk screening plus offset-ring validation only')
    return dict(found=False,action=None,trials=trials,scope='no finite sampled-disk witness found; not an infeasibility proof')


def geometry(env,action):
    x,q=env._x.copy(),env._q.copy()
    c,_=env._candidate(x,q,env._path_state(env._u)[1],np.asarray(action,np.float32).astype(float)*env.r_max,
                        1.,env._previous_n,structured=False)
    walls=[]
    for g in range(env.checker.model.ngeom):
        name=mujoco.mj_id2name(env.checker.model,mujoco.mjtObj.mjOBJ_BODY,int(env.checker.model.geom_bodyid[g])) or ''
        if 'aviator_wall' in name:walls.append(name)
    def name(index):
        cloud,wall=divmod(int(index),len(walls));owner,body,_=env.checker.clouds[cloud]
        return dict(pair_index=int(index),cloud_index=cloud,arm='left' if owner==0 else 'right',
            body=mujoco.mj_id2name(env.checker.model,mujoco.mjtObj.mjOBJ_BODY,body),wall=walls[wall])
    pairs=[];mins=[]
    for fraction in np.linspace(0,1,6):
        values=pair_distances(env.checker,(1-fraction)*x+fraction*c['x_next'],(1-fraction)*q+fraction*c['q_next'])
        index=int(np.argmin(values));pairs.append(values.tolist())
        mins.append(dict(fraction=float(fraction),clearance_m=float(values[index]),**name(index)))
    assert abs(min(r['clearance_m'] for r in mins)-c['d_actual_m'])<1e-10
    d0=np.asarray(pairs[0]);d1=np.asarray(pairs[-1])
    limiting=int(np.argmin(d0));endlim=int(np.argmin(d1))
    return dict(action=np.asarray(action).tolist(),check=env._json_safe_candidate(c),sample_minima=mins,
        initial_limiting_pair=name(limiting),endpoint_limiting_pair=name(endlim),
        active_pair_switch=limiting!=endlim,all_pair_start=pairs[0],all_pair_endpoint=pairs[-1],
        endpoint_min_change_m=float(d1.min()-d0.min()),
        initial_pair_change_m=float(d1[limiting]-d0[limiting]),
        pair_delta_per_dt=((d1-d0)/env.dt).tolist(),
        rate_scope='finite-step pair-wise changes per dt; not an instantaneous derivative')


def run(a):
    require_memory_limit();a.output.mkdir(parents=True,exist_ok=False);started=time.monotonic()
    def status(**kw):dump(a.output/'status.json',dict(execution_completed=False,actor_trained=False,elapsed_s=time.monotonic()-started,**kw))
    source=ROOT/'outputs/gfr_feasible_set_ablation_gpu_20261127'
    j3=ROOT/'outputs/gfr_student_aggregation_gpu_20261127'
    results=json.loads((source/'results.json').read_text())
    models=[m for m in results['models'] if m['group']=='A_tie_continuity']
    states_path=ROOT/'outputs/gfr_foresight_n0_20261126/states.json'
    jobs={s['id']:s for s in json.loads(states_path.read_text()) if s['id'] in ('s008','s009')}
    files=[Path(__file__),source/'results.json',states_path,ROOT/'hil-serl/tools/gfr1_clearance_variants.py']
    for model in models:
        seed=model['seed'];files.extend([Path(model['checkpoint']),source/f'sets_seed{seed}.npz',
            j3/f'seed_{seed}/C/dataset.npz',j3/f'seed_{seed}/C/dataset_metadata.json'])
        for sid in jobs:files.extend([source/'evaluations'/model['model']/f'{sid}.json',
            source/'failure_diagnostics'/f"{model['model']}_{sid}.json"])
    deps=json.loads((source/'protocol.json').read_text())['sources'];assert all(sha(p)==h for p,h in deps.items())
    hashes={str(p):sha(p) for p in files};hashes.update(deps)
    dump(a.output/'protocol.json',dict(stage='J5-0 diagnostics only',cases='three J4-A seeds times s008/s009',
        no_training=True,beta=1,dt=.005,action_units='normalized [-1,1]^2; physical redundancy r=1.5*action',
        signed_distance='directional search for opposite feasibility label within U;16/32 angles and local refinement at rejected proposal; bisection5e-5',
        radius_warning='found opposite witness gives an upper bound on true distance; unsampled holes and directions are not excluded',
        domain='U boundary alone is not a failure; disk intersections with U only',
        sampled_interior_delta=DELTA,screen='9x9 lattice restricted to disk',validation='four radial shells x32 offset directions',
        selection='nearest among max64 grid or boundary-offset candidates passing both patterns; no exact nearest-robust claim',
        interventions='one substituted action, then same frozen Actor to original common progress target; separate from autonomous success',
        teacher_radius_comparison='same-state original and J4 rules at rejection; also nearest actual repair training state, using saved labels',
        geometry='same mesh-cloud/wall metric and same six swept samples; report active pairs and endpoint trends',
        stop='finish diagnostics; no J5-1 until field validity and matched sampling budget defined',sources=hashes))
    install_guards();reports=[]
    for model in models:
        seed=model['seed'];actor=FrozenActor(model['checkpoint'])
        with np.load(j3/f'seed_{seed}/C/dataset.npz') as d:training={k:d[k].copy() for k in d.files}
        with np.load(source/f'sets_seed{seed}.npz') as d:targets=d['continuity_targets'].copy()
        meta=json.loads((j3/f'seed_{seed}/C/dataset_metadata.json').read_text())
        for sid,job in jobs.items():
            name=f'seed{seed}_{sid}';directory=a.output/name;directory.mkdir()
            episode=json.loads((source/'evaluations'/model['model']/f'{sid}.json').read_text())
            last=episode['rows'][-1];state=np.asarray(last['state_before']);raw=np.asarray(last['action'],np.float32)
            pool=json.loads((source/'failure_diagnostics'/f"{model['model']}_{sid}.json").read_text())['rows']
            env=make_env(job['record']);audit=CollisionChecker(job['record']['true_model'])
            try:
                status(phase='failure_trace',case=name)
                traces=[]
                for row in episode['rows'][-11:]:
                    unpack_state(env,row['state_before'])
                    np.testing.assert_array_equal(actor(env.last_policy_observation),np.asarray(row['action'],np.float32))
                    g=geometry(env,row['action'])
                    traces.append(dict(step=row['step'],passed=row['passed'],
                        action_jump=float(np.linalg.norm(np.asarray(row['action'])-env._r_prev/env.r_max)),**g))
                dump(directory/'approach_trace.json',traces)
                oracle=Oracle(env,state,lambda n:status(phase='boundary_checks',case=name,checker_queries=n))
                obs=env.last_policy_observation.copy();assert not oracle.ask(raw)['feasible']
                previous=np.asarray(state[45:47]/env.r_max,np.float32)
                outside=boundary(oracle,raw,True);assert outside['nearest_found'] is not None
                previous_radius=boundary(oracle,previous)
                robust=robust_choice(oracle,raw,outside,pool)
                nearest=np.asarray(outside['nearest_found']['opposite_action'],np.float32)
                feasible=[r for r in pool if r['feasible']];best=max(r['score'] for r in feasible)
                ties=[r for r in feasible if abs(r['score']-best)<=1e-12]
                old_label=np.asarray(ties[0]['action'],np.float32)
                tie_label=np.asarray(min(ties,key=lambda r:np.sum((np.asarray(r['action'])-previous)**2))['action'],np.float32)
                actions={'previous':previous,'nearest_found_feasible':nearest,'old_teacher_rule':old_label,'J4_continuity_rule':tie_label}
                if robust['found']:actions['sampled_interior']=np.asarray(robust['action'],np.float32)
                radii={'previous':previous_radius}
                features={'rejected_actor':geometry(env,raw)}
                for key,action in actions.items():
                    radii.setdefault(key,boundary(oracle,action))
                    features[key]=geometry(env,action)
                dump(directory/'boundary.json',dict(actor=outside,actions=radii,robust_selection=robust,features=features,
                    checker_queries=len(oracle.cache)))
                interventions={}
                for key in ('previous','nearest_found_feasible','sampled_interior'):
                    if key not in actions:continue
                    status(phase='single_action_counterfactual',case=name,intervention=key)
                    path=trajectory(env,audit,actor,state,episode['target_u'],first=actions[key])
                    dump(directory/f'continuation_{key}.json',path)
                    interventions[key]=dict(completed=path['completed'],additional_accepted_steps=path['accepted_steps'],
                        total_accepted_steps=episode['accepted_steps']+path['accepted_steps'],
                        action=actions[key].tolist(),teacher_assisted=True)
                # Compare actual saved old/J4 labels at the same nearest repair
                # training state, not merely the rules at an unseen failure.
                ids=np.asarray([i for i,m in enumerate(meta) if m['case']==job['record']['case'] and training['repair'][i]])
                distances=np.linalg.norm((training['observations'][ids]-obs)/actor.actor.scale.detach().cpu().numpy(),axis=1)
                index=int(ids[np.argmin(distances)])
                train_oracle=Oracle(env,training['states'][index],lambda n:status(phase='saved_label_radius',case=name,checker_queries=n))
                saved_radii={}
                for key,action in [('original',training['actions'][index]),('J4',targets[index])]:
                    assert train_oracle.ask(action)['feasible'];saved_radii[key]=boundary(train_oracle,action)
                dump(directory/'saved_teacher_comparison.json',dict(sample_index=index,metadata=meta[index],
                    normalized_observation_distance=float(distances.min()),labels=saved_radii))
                report=dict(seed=seed,state=sid,accepted_before_rejection=episode['accepted_steps'],
                    clearance_shortfall_mm=1000*(env.d_safe-features['rejected_actor']['check']['d_actual_m']),
                    actor_action=raw.tolist(),previous_action=previous.tolist(),
                    last_action_jump=traces[-1]['action_jump'],preceding_jumps=[x['action_jump'] for x in traces[:-1]],
                    signed_action_distance_estimate=outside['signed_distance_estimate'],
                    coarse_signed_distance_estimate=outside['coarse_signed_distance_estimate'],
                    previous_directly_feasible=previous_radius['center_feasible'],
                    previous_signed_radius_estimate=previous_radius['signed_distance_estimate'],
                    sampled_interior_found=robust['found'],sampled_delta=DELTA,
                    active_pairs=features['rejected_actor']['sample_minima'],
                    interventions=interventions,teacher_radius_estimates={k:v['signed_distance_estimate'] for k,v in saved_radii.items()},
                    rejection_rule_radius_estimates={k:radii[k]['signed_distance_estimate'] for k in ('old_teacher_rule','J4_continuity_rule')},
                    checker_queries=len(oracle.cache)+len(train_oracle.cache),continuous_radius_certified=False)
                reports.append(report);dump(a.output/'results.partial.json',reports)
            finally:env.close()
        assert actor.unchanged()
    assert all(sha(p)==h for p,h in hashes.items())
    dump(a.output/'results.json',dict(cases=reports,actor_updates=0,inputs_unchanged=True,
        gpu=torch.cuda.get_device_name(),elapsed_s=time.monotonic()-started,
        interpretation='Directional distances, sampled internal neighborhoods and one-action interventions only; no continuous field qualification or autonomous improvement claim'))
    dump(a.output/'status.json',dict(phase='completed_J5_0',execution_completed=True,cases=len(reports),
        actor_trained=False,J5_1_started=False,heldout_queried=False,elapsed_s=time.monotonic()-started))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True)
    a=p.parse_args();a.output=a.output.resolve()
    if a.output.exists():p.error('Refuse existing output')
    try:run(a)
    except Exception as exc:
        if a.output.exists():
            dump(a.output/'failure.json',dict(error=repr(exc),traceback=traceback.format_exc()))
            dump(a.output/'status.json',dict(phase='stopped_error',execution_completed=False,error=repr(exc)))
        raise
