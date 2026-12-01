"""J5-0b: local checker boundary, normal and state-response qualification.

No training, new control policy, or held-out-state access. All fitted quantities
are diagnostic local models, not acceptance certificates or learned policies.
"""
import argparse
import json
from pathlib import Path
import time
import traceback

import mujoco
import numpy as np

from tools.gfr12_interior_diagnosis import Oracle, ray_crossings
from tools.gfr7_n0_qualify import FrozenActor
from tools.gfr2_teacher import make_env
from tools.gfr3_demo_transitions import pack_state, unpack_state
from tools.gfr1_train_direct_only import install_guards
from tools.gfr1_clearance_variants import pair_distances
from tools.gfr1_remount_evaluate import ROOT, dump, sha
from tools.gfr4_common import require_memory_limit


def angle(a,b):
    a,b=np.asarray(a),np.asarray(b)
    den=np.linalg.norm(a)*np.linalg.norm(b)
    return None if den<1e-18 else float(np.rad2deg(np.arccos(np.clip(a@b/den,-1,1))))


def candidate(env,a,x=None,q=None,velocity=None,basis=None):
    return env._candidate(env._x if x is None else x,env._q if q is None else q,
        env._path_state(env._u)[1] if velocity is None else velocity,
        np.asarray(a,np.float32).astype(float)*env.r_max,1.,
        env._previous_n if basis is None else basis,structured=False)[0]


def point_distance_gradient(checker,x,q,pair):
    """Analytic point/box normal times MuJoCo point Jacobian, frozen winner.

    Exactly reproduces the sampled-cloud distance metric, not a smooth signed
    distance to the complete mesh. Winner switches are recorded separately.
    """
    m,d=checker.model,checker.data
    d.qpos[checker.joint_adr]=q;d.qpos[checker.wheel_adr]=x;mujoco.mj_forward(m,d)
    cloud,wall=divmod(int(pair),len(checker.walls))
    _,body,points=checker.clouds[cloud]
    center,half,rot=checker.walls[wall];sign=checker.wall_sign[wall]
    xyz=points@d.xmat[body].reshape(3,3).T+d.xpos[body]
    local=(xyz-center)@rot;excess=np.abs(local)-half
    positive=np.maximum(excess,0);outside=np.linalg.norm(positive,axis=1)
    distances=np.where(outside>0,outside,sign*local[:,2]-half[2])
    order=np.argsort(distances);j=int(order[0])
    normal=positive[j]*np.sign(local[j])/outside[j] if outside[j]>0 else np.array([0.,0.,sign])
    world=rot@normal
    jac=np.zeros((3,m.nv));jr=np.zeros_like(jac)
    mujoco.mj_jac(m,d,jac,jr,xyz[j],body)
    qdofs=[int(m.jnt_dofadr[np.flatnonzero(m.jnt_qposadr==adr)[0]]) for adr in checker.joint_adr]
    xdofs=[int(m.jnt_dofadr[np.flatnonzero(m.jnt_qposadr==adr)[0]]) for adr in checker.wheel_adr]
    return dict(distance=float(distances[j]),gradient_q=(world@jac[:,qdofs]),
        gradient_x=(world@jac[:,xdofs]),vertex=j,pair=int(pair),
        nearest_vertex_gap_m=float(distances[order[1]]-distances[j]),
        outside_box=bool(outside[j]>0))


def endpoint(env,a,pair):
    c=candidate(env,a)
    vals=pair_distances(env.checker,c['x_next'],c['q_next'])
    return float(vals[pair]-env.d_safe),c


def fd_gradient(env,a,pair,h):
    grad=[];winners=[]
    for axis in range(2):
        delta=np.eye(2)[axis]*h
        ap=np.asarray(a+delta,np.float32);am=np.asarray(a-delta,np.float32)
        gp,cp=endpoint(env,ap,pair);gm,cm=endpoint(env,am,pair)
        grad.append((gp-gm)/float(ap[axis]-am[axis]))
        for c in (cp,cm):
            detail=point_distance_gradient(env.checker,c['x_next'],c['q_next'],pair)
            winners.append(detail['vertex'])
    return np.array(grad),winners


def boundary_left(oracle,action,tolerance=1e-7):
    raw=np.asarray(action,np.float32)
    inside=oracle.ask(raw)['feasible']
    result=ray_crossings(oracle,raw,[0. if inside else np.pi])
    hit=result['nearest_found']
    if hit is None:return None
    a=np.asarray(hit['same_action'],np.float32);b=np.asarray(hit['opposite_action'],np.float32)
    coarse=(a+b).astype(float)/2
    for _ in range(30):
        if np.linalg.norm(a-b)<=tolerance:break
        mid=((a.astype(float)+b)/2).astype(np.float32)
        if np.array_equal(mid,a) or np.array_equal(mid,b):break
        if oracle.ask(mid)['feasible']==inside:a=mid
        else:b=mid
    return dict(center=((a.astype(float)+b)/2).tolist(),endpoints=[a.tolist(),b.tolist()],
        endpoint_labels=[inside,not inside],width=float(np.linalg.norm(a-b)),
        coarse_center=coarse.tolist(),refinement_shift=float(np.linalg.norm((a.astype(float)+b)/2-coarse)))


def samples(env,oracle,center,pair,size,span,shift=0.):
    rows=[]
    for dx in np.linspace(-span,span,size)+shift:
        for dy in np.linspace(-span,span,size)+shift:
            a=np.asarray(center)+[dx,dy]
            if np.max(np.abs(a))>1:continue
            check=oracle.ask(a);g,c=endpoint(env,a,pair)
            detail=point_distance_gradient(env.checker,c['x_next'],c['q_next'],pair)
            allpair=pair_distances(env.checker,c['x_next'],c['q_next'])
            rows.append(dict(action=np.asarray(a,np.float32).tolist(),g=g,feasible=check['feasible'],
                reasons=check['reasons'],vertex=detail['vertex'],endpoint_active_pair=int(np.argmin(allpair)),
                endpoint_m=c['d_endpoint_m'],swept_m=c['d_swept_m']))
    return rows


def metrics(rows,center,intercept,gradient,ambiguous=1e-7):
    observed=np.array([r['g'] for r in rows]);a=np.array([r['action'] for r in rows])
    pred=intercept+(a-np.asarray(center))@np.asarray(gradient)
    actual=np.array([r['feasible'] for r in rows]);guess=pred>=-1e-9
    mask=np.abs(observed)>ambiguous
    return dict(n=len(rows),away_from_boundary=int(mask.sum()),
        max_abs_g_error_m=float(np.max(np.abs(pred-observed))),
        mean_abs_g_error_m=float(np.mean(np.abs(pred-observed))),
        false_accept=int(np.sum(guess&~actual)),false_reject=int(np.sum(~guess&actual)),
        false_accept_away=int(np.sum(guess&~actual&mask)),false_reject_away=int(np.sum(~guess&actual&mask)),
        endpoint_vs_checker_disagreements=int(np.sum((observed>=-1e-9)!=actual)))


def integrate_substeps(env,action,count):
    """Independent refinement of the same midpoint ODE over the SAME 5 ms.

    Hold nominal reference velocity and normalized proposal fixed. Preserve
    transported null orientation. Diagnostic only: not a different task speed.
    """
    x,q=env._x.copy(),env._q.copy();nprev=env._previous_n
    velocity=env._path_state(env._u)[1];r=np.asarray(action,np.float32).astype(float)*env.r_max
    h=env.dt/count
    for _ in range(count):
        _,n,he,hx,_=env._lift(x,q,velocity,nprev)
        xm=x+.5*h*velocity;qm=q+.5*h*(he+hx+n@r)
        _,nm,hem,hxm,_=env._lift(xm,qm,velocity,n)
        q=q+h*(hem+hxm+nm@r);x=x+h*velocity;nprev=nm
    return x,q


def qualify_state(env,row,dense):
    state=np.asarray(row['state_before']);obs=unpack_state(env,state).copy()
    oracle=Oracle(env,state,lambda n:None);raw=np.asarray(row['action'],np.float32)
    bd=boundary_left(oracle,raw)
    if bd is None:return dict(step=row['step'],qualified=False,reason='no_local_boundary')
    center=np.asarray(bd['center']);c=candidate(env,center)
    vals=pair_distances(env.checker,c['x_next'],c['q_next']);pair=int(np.argmin(vals))
    g0=float(vals[pair]-env.d_safe)
    detail=point_distance_gradient(env.checker,c['x_next'],c['q_next'],pair)
    assert abs(detail['distance']-vals[pair])<1e-12
    fd={};vertices=[]
    for h in (1e-3,3e-4,1e-4):
        grad,w=fd_gradient(env,center,pair,h);fd[str(h)]=grad.tolist();vertices.extend(w)
    reference=np.asarray(fd['0.0003'])
    _,n,he,hx,_=env._lift(env._x,env._q,env._path_state(env._u)[1],env._previous_n)
    first_order=env.dt*env.r_max*(detail['gradient_q']@n)
    # Chain-rule check: exact point Jacobian with numerically differentiated
    # finite-step integrator; explicitly NOT an all-analytic integrator derivative.
    dq=np.empty((14,2))
    for axis in range(2):
        ap=np.asarray(center+np.eye(2)[axis]*3e-4,np.float32)
        am=np.asarray(center-np.eye(2)[axis]*3e-4,np.float32)
        dq[:,axis]=(candidate(env,ap)['q_next']-candidate(env,am)['q_next'])/(ap[axis]-am[axis])
    chain=detail['gradient_q']@dq
    # Independent joint-coordinate differentiation validates point-Jacobian metric.
    qfd=[]
    for j in range(14):
        qp=c['q_next'].copy();qm=qp.copy();qp[j]+=1e-6;qm[j]-=1e-6
        qfd.append((pair_distances(env.checker,c['x_next'],qp)[pair]-pair_distances(env.checker,c['x_next'],qm)[pair])/2e-6)
    train=samples(env,oracle,center,pair,41 if dense else 9,.08)
    aa=np.array([r['action'] for r in train])-center;yy=np.array([r['g'] for r in train])
    coef=np.linalg.lstsq(np.c_[np.ones(len(aa)),aa],yy,rcond=None)[0]
    validation=samples(env,oracle,center,pair,12,.075,shift=.000371)
    # Count sampled feasibility transitions along both coordinate directions.
    transitions=[]
    for axis in range(2):
        groups={}
        for r in train:groups.setdefault(r['action'][1-axis],[]).append(r)
        for values in groups.values():
            ordered=sorted(values,key=lambda r:r['action'][axis]);labels=[r['feasible'] for r in ordered]
            transitions.append(sum(a!=b for a,b in zip(labels,labels[1:])))
    # Move along the fitted feasible normal at held-out action offsets; checker decides.
    direction=coef[1:]/np.linalg.norm(coef[1:]);normal_checks=[]
    for offset in (.001,.005,.02):
        plus=oracle.ask(center+offset*direction);minus=oracle.ask(center-offset*direction)
        normal_checks.append(dict(offset=offset,toward_feasible=plus['feasible'],away_feasible=minus['feasible']))
    observation_errors=[]
    xr=obs[:2].astype(float)*[1.,.1];qr=obs[4:18].astype(float)*np.pi
    vr=obs[2:4].astype(float)*[1.,.1];nr=obs[64:92].astype(float).reshape(14,2)
    for a in (raw,center,center+.02*direction):
        exact=candidate(env,a);reconstructed=candidate(env,a,x=xr,q=qr,velocity=vr,basis=nr)
        observation_errors.append(dict(action=np.asarray(a).tolist(),
            q_endpoint_error=float(np.max(np.abs(exact['q_next']-reconstructed['q_next']))),
            clearance_error_m=float(reconstructed['d_actual_m']-exact['d_actual_m']),
            acceptance_agreement=bool(exact['feasible']==reconstructed['feasible'])))
    integration=[]
    if dense:
        for a_name,a in [('actor',raw),('boundary',center),('inside',center+.02*direction)]:
            ref=candidate(env,a)
            for count in (1,2,4):
                xx,qq=integrate_substeps(env,a,count)
                if count==1:np.testing.assert_allclose(qq,ref['q_next'],atol=1e-13,rtol=0)
                distance=pair_distances(env.checker,xx,qq)[pair]
                integration.append(dict(action=a_name,substeps=count,
                    q_endpoint_difference=float(np.max(np.abs(qq-ref['q_next']))),
                    endpoint_g=float(distance-env.d_safe),
                    endpoint_difference_m=float(distance-ref['d_endpoint_m'])))
    np.testing.assert_array_equal(pack_state(env),state)
    result=dict(step=row['step'],actual_accepted=row['passed'],raw_action=raw.tolist(),observation=obs.tolist(),
        boundary=bd,pair=pair,vertex=detail['vertex'],vertex_gap_m=detail['nearest_vertex_gap_m'],
        fd_gradients=fd,finite_difference_vertex_switch=bool(len(set(vertices+[detail['vertex']]))>1),
        analytic_first_order_gradient=first_order.tolist(),chain_rule_gradient=chain.tolist(),
        analytic_q_gradient_error=float(np.max(np.abs(np.asarray(qfd)-detail['gradient_q']))),
        first_order_angle_deg=angle(reference,first_order),chain_angle_deg=angle(reference,chain),
        first_order_relative_error=float(np.linalg.norm(reference-first_order)/np.linalg.norm(reference)),
        chain_relative_error=float(np.linalg.norm(reference-chain)/np.linalg.norm(reference)),
        fd_relative_spread=float(max(np.linalg.norm(np.asarray(v)-reference) for v in fd.values())/np.linalg.norm(reference)),
        fit_intercept=float(coef[0]),fit_gradient=coef[1:].tolist(),fit_angle_deg=angle(reference,coef[1:]),
        validation=metrics(validation,center,coef[0],coef[1:]),
        linearization_validation=metrics(validation,center,g0,reference),
        max_sampled_line_transitions=max(transitions),
        endpoint_pairs_in_grid=sorted(set(r['endpoint_active_pair'] for r in train)),
        vertices_in_grid=sorted(set(r['vertex'] for r in train)),
        normal_checks=normal_checks,observation_reconstruction=observation_errors,
        integration_sensitivity=integration,checker_queries=len(oracle.cache),
        grid=train if dense else None,validation_samples=validation)
    result['local_gate']=bool(result['fd_relative_spread']<.01 and result['fit_angle_deg']<5
        and result['chain_relative_error']<.01 and max(transitions)<=1
        and result['validation']['max_abs_g_error_m']<=1e-7
        and result['validation']['false_accept_away']==0 and result['validation']['false_reject_away']==0
        and all(r['toward_feasible'] and not r['away_feasible'] for r in normal_checks))
    return result


def run(args):
    require_memory_limit();install_guards();start=time.monotonic()
    out=args.output.resolve();out.mkdir(parents=True,exist_ok=False)
    source=ROOT/'outputs/gfr_feasible_set_ablation_gpu_20261127'
    previous=ROOT/'outputs/gfr_interior_diagnosis_gpu_20261127'
    deps=json.loads((previous/'protocol.json').read_text())['sources']
    assert all(sha(p)==h for p,h in deps.items()),'Frozen source changed'
    models=[m for m in json.loads((source/'results.json').read_text())['models'] if m['group']=='A_tie_continuity']
    jobs={s['id']:s for s in json.loads((ROOT/'outputs/gfr_foresight_n0_20261126/states.json').read_text()) if s['id'] in ('s008','s009')}
    dump(out/'protocol.json',dict(stage='J5-0b',scope='6 development failure approaches, last11 actual states each',
        no_training=True,no_heldout=True,beta=1,dt=.005,actor_device='cuda',
        boundary='full DirectOnly checker; original thresholds; 1e-7 action bracket refinement',
        grids='41x41 at final6 states;9x9 at preceding60; width +/-.08; disjoint12x12 validation +/-.075 shifted .000371',
        gradients='FD eps .001/.0003/.0001; affine fit; analytic point/box Jacobian times dt*N*rmax; hybrid finite-integrator chain rule',
        qualification=dict(fd_relative_spread=.01,fit_normal_angle_deg=5,chain_relative_error=.01,
            fit_max_error_m=1e-7,ambiguous_band_m=1e-7,max_sampled_line_transitions=1,false_classifications_away=0),
        integration='same physical5ms, same proposal;1/2/4 midpoint substeps diagnostic only',
        feature_audit='reconstruct x,q,xdot,current basis from128input float32; retains calibrated model; NOT proof of student learnability or cross-install sufficiency',
        prediction='stale local planes at lags1/3/5 vs fresh planes; no future-state labels fitted into stale plane',
        stop='finish qualification; no J5-1 training',sources={**deps,str(Path(__file__).resolve()):sha(__file__)}))
    cases=[]
    for model in models:
        actor=FrozenActor(model['checkpoint']);seed=model['seed']
        for sid,job in jobs.items():
            episode=json.loads((source/'evaluations'/model['model']/f'{sid}.json').read_text())
            env=make_env(job['record']);name=f'seed{seed}_{sid}';directory=out/name;directory.mkdir();states=[]
            try:
                for index,row in enumerate(episode['rows'][-11:]):
                    dump(out/'status.json',dict(phase='qualifying_boundary',case=name,state_index=index,
                        completed_cases=len(cases),elapsed_s=time.monotonic()-start,actor_trained=False))
                    obs=unpack_state(env,row['state_before'])
                    np.testing.assert_array_equal(actor(obs),np.asarray(row['action'],np.float32))
                    result=qualify_state(env,row,index==10);states.append(result)
                    dump(directory/f"state_{row['step']:04d}.json",result)
                prediction=[]
                for lag in (1,3,5):
                    for i in range(lag,len(states)):
                        prev,now=states[i-lag],states[i]
                        pred=metrics(now['validation_samples'],prev['boundary']['center'],prev['fit_intercept'],prev['fit_gradient'])
                        raw=np.asarray(now['raw_action'])
                        pred['actual_actor_predicted_accept']=bool(prev['fit_intercept']+(raw-np.asarray(prev['boundary']['center']))@np.asarray(prev['fit_gradient'])>=-1e-9)
                        pred.update(lag=lag,from_step=prev['step'],to_step=now['step'],actual_actor_accepted=now['actual_accepted'],
                            normalized_obs_delta=float(np.linalg.norm(np.asarray(now['observation'])-prev['observation'])),
                            normal_change_deg=angle(prev['fit_gradient'],now['fit_gradient']))
                        prediction.append(pred)
                dump(directory/'temporal_prediction.json',prediction)
                summary=dict(seed=seed,state=sid,qualified_local_states=sum(s['local_gate'] for s in states),
                    states=len(states),last=states[-1],prediction=prediction,
                    maximum_fit_error_m=max(s['validation']['max_abs_g_error_m'] for s in states),
                    max_fd_spread=max(s['fd_relative_spread'] for s in states),
                    max_analytic_q_gradient_error=max(s['analytic_q_gradient_error'] for s in states))
                summary['last']={k:v for k,v in summary['last'].items() if k not in ('grid','validation_samples','observation')}
                cases.append(summary);dump(out/'results.partial.json',cases)
                print(json.dumps(dict(case=name,qualified=summary['qualified_local_states'],max_error=summary['maximum_fit_error_m'])),flush=True)
            finally:env.close()
        assert actor.unchanged()
    assert all(sha(p)==h for p,h in deps.items())
    dump(out/'results.json',dict(cases=cases,completed=True,actor_trained=False,heldout_queried=False))
    dump(out/'status.json',dict(phase='completed_J5_0b',execution_completed=True,cases=len(cases),
        actor_trained=False,J5_1_started=False,heldout_queried=False,elapsed_s=time.monotonic()-start))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True)
    args=p.parse_args()
    try:run(args)
    except Exception:
        if args.output.exists():dump(args.output/'error.json',dict(error=traceback.format_exc()))
        raise
