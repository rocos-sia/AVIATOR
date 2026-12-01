"""J5-1B fixed-pool teacher preflight, followed by paired CUDA BC if qualified.

Only repair labels change. No new states/actions, no online repair, and no
hyperparameter selection based on evaluation results. Stop if labels coincide.
"""
import argparse
import copy
import json
from pathlib import Path
import time
import traceback

import numpy as np
import torch

from tools.gfr11_feasible_sets import get_candidates,train,repair_audit,motion_summary
from tools.gfr9_local_bc import Policy,evaluate,fitting_audit
from tools.gfr7_n0_qualify import FrozenActor
from tools.gfr7_n0i_feasibility import assess
from tools.gfr13_boundary_qualification import candidate,fd_gradient,point_distance_gradient,angle
from tools.gfr1_clearance_variants import pair_distances
from tools.gfr2_teacher import make_env
from tools.gfr3_demo_transitions import unpack_state,pack_state
from tools.gfr1_train_direct_only import install_guards
from tools.gfr1_remount_evaluate import ROOT,dump,sha
from tools.gfr4_common import require_memory_limit

SEEDS=(11,23,37)
NUMERIC_M=1e-7
ROBUST_M=2e-5
DELTA_M=NUMERIC_M+ROBUST_M
LAMBDA_PREVIOUS=1.
LAMBDA_ACTOR=.1


def normal_audit(env,action,pair):
    c=candidate(env,action)
    info=point_distance_gradient(env.checker,c['x_next'],c['q_next'],pair)
    derivatives=[];vertices=[]
    for epsilon in (1e-3,3e-4,1e-4):
        # At the action-box edge use inward finite differences, without probing
        # outside the policy action domain.
        derivative=[]
        for axis in range(2):
            plus=np.asarray(action,float).copy();minus=plus.copy()
            plus[axis]=min(1.,plus[axis]+epsilon);minus[axis]=max(-1.,minus[axis]-epsilon)
            plus=plus.astype(np.float32);minus=minus.astype(np.float32)
            values=[]
            for a in (plus,minus):
                ca=candidate(env,a)
                detail=point_distance_gradient(env.checker,ca['x_next'],ca['q_next'],pair)
                values.append(detail['distance']);vertices.append(detail['vertex'])
            derivative.append((values[0]-values[1])/float(plus[axis]-minus[axis]))
        derivatives.append(np.asarray(derivative))
    reference=derivatives[1];norm=float(np.linalg.norm(reference))
    _,basis,_,_,_=env._lift(env._x,env._q,env._path_state(env._u)[1],env._previous_n)
    analytic=env.dt*env.r_max*(info['gradient_q']@basis)
    spread=max(np.linalg.norm(g-reference) for g in derivatives)/max(norm,1e-15)
    rel=np.linalg.norm(analytic-reference)/max(norm,1e-15);deg=angle(analytic,reference)
    stable=len(set(vertices+[info['vertex']]))==1
    return dict(reliable=bool(norm>1e-8 and spread<.01 and rel<.05 and deg is not None and deg<5 and stable),
        gradient=reference.tolist(),analytic=analytic.tolist(),norm=norm,relative_spread=float(spread),
        analytic_relative_error=float(rel),angle_deg=deg,nearest_vertex_stable=stable,
        pair=int(pair),vertex=info['vertex'],scope='local to audited actions; no global smoothness guarantee')


def relabel(env,state,candidates,a_label,original,obs):
    unpack_state(env,state);before=pack_state(env)
    previous=np.asarray(state[45:47]/env.r_max,np.float32)
    raw=original(obs)
    c=candidate(env,raw);distances=pair_distances(env.checker,c['x_next'],c['q_next'])
    pair=int(np.argmin(distances));raw_g=float(distances[pair]-env.d_safe)
    norm=normal_audit(env,raw,pair)
    # Every candidate retains its original full checker feasibility. End-point
    # pair g is an additional teacher criterion, never a replacement checker.
    pool=[];unique=set()
    for recorded in candidates['candidates']:
        a=np.asarray(recorded['action'],np.float32)
        if a.tobytes() in unique:continue
        unique.add(a.tobytes());checked=assess(env,a)
        assert checked['feasible']==recorded['feasible']
        assert abs(checked['score']-recorded['score'])<1e-9
        if not checked['feasible']:continue
        end=candidate(env,a);values=pair_distances(env.checker,end['x_next'],end['q_next'])
        g=float(values[pair]-env.d_safe)
        objective=float(LAMBDA_PREVIOUS*np.sum((a-previous)**2)+LAMBDA_ACTOR*np.sum((a-raw)**2))
        pool.append(dict(action=a.tolist(),g_m=g,endpoint_min_margin_m=float(values.min()-env.d_safe),
            objective=objective,meets_interior=bool(g>=DELTA_M),
            directional_action_margin_estimate=g/max(norm['norm'],1e-15)))
    assert pool
    a_row=next(p for p in pool if np.array_equal(np.asarray(p['action'],np.float32),a_label))
    eligible=[p for p in pool if p['meets_interior']]
    reason=None;chosen=a_row;selected_normal=None
    if not norm['reliable']:reason='unreliable_normal_at_original_actor'
    elif not eligible:reason='no_existing_candidate_meets_extra_margin'
    else:
        # Preserve a reliable original proposal only when it already belongs
        # to the shared pool; do not add a B-only candidate.
        matching=[p for p in eligible if np.array_equal(np.asarray(p['action'],np.float32),raw)]
        chosen=matching[0] if matching else min(eligible,key=lambda p:p['objective'])
        selected_normal=normal_audit(env,np.asarray(chosen['action'],np.float32),pair)
        if not selected_normal['reliable']:
            reason='unreliable_normal_at_selected_candidate';chosen=a_row
    result=np.asarray(chosen['action'],np.float32)
    assert assess(env,result)['feasible'];np.testing.assert_array_equal(pack_state(env),before)
    changed=not np.array_equal(result,a_label)
    return dict(label=result.tolist(),a_label=np.asarray(a_label).tolist(),original_action=raw.tolist(),
        previous_action=previous.tolist(),changed=changed,fallback=reason,normal=norm,selected_normal=selected_normal,
        raw_g_m=raw_g,A=a_row,B=chosen,eligible_count=len(eligible),feasible_count=len(pool),
        A_distance_previous=float(np.linalg.norm(a_label-previous)),B_distance_previous=float(np.linalg.norm(result-previous)),
        A_distance_original=float(np.linalg.norm(a_label-raw)),B_distance_original=float(np.linalg.norm(result-raw)),
        candidates=pool,full_checker_passed=True)


def input_audit(arrays,meta,ids,rows,scale):
    obs=arrays['observations'][ids];normalized=obs/scale
    close=[];exact=[]
    for j,i in enumerate(ids):
        others=[k for k,v in enumerate(ids) if meta[int(v)]['case']!=meta[int(i)]['case']]
        if not others:continue
        k=min(others,key=lambda k:float(np.linalg.norm(normalized[j]-normalized[k])))
        distance=float(np.linalg.norm(normalized[j]-normalized[k]))
        def actions(row,robust):
            return {np.asarray(p['action'],np.float32).tobytes() for p in row['candidates'] if not robust or p['meets_interior']}
        common=len(actions(rows[j],False)&actions(rows[k],False))
        robust_common=len(actions(rows[j],True)&actions(rows[k],True))
        detail=dict(index=int(i),other_index=int(ids[k]),distance=distance,common_feasible_candidates=common,
            common_interior_candidates=robust_common)
        close.append(detail)
        if np.array_equal(obs[j],obs[k]):exact.append(detail)
    return dict(nearest_cross_case=sorted(close,key=lambda r:r['distance'])[:20],exact_observation_matches=exact,
        close_threshold=1.,close_pairs=sum(r['distance']<=1 for r in close),
        close_without_common_sampled_action=sum(r['distance']<=1 and r['common_feasible_candidates']==0 for r in close),
        conclusion='Common candidate is a compatibility witness; no shared finite candidate does NOT prove disjoint continuous sets. No input sufficiency or unseen-installation claim.')


def run(args):
    require_memory_limit();install_guards();start=time.monotonic();out=args.output.resolve();out.mkdir(parents=True,exist_ok=False)
    def status(**kw):dump(out/'status.json',dict(execution_completed=False,elapsed_s=time.monotonic()-start,**kw))
    j1=ROOT/'outputs/gfr_local_feasible_bc_gpu_20261127';j3=ROOT/'outputs/gfr_student_aggregation_gpu_20261127'
    j4=ROOT/'outputs/gfr_feasible_set_ablation_gpu_20261127';j5=ROOT/'outputs/gfr_boundary_qualification_gpu_20261127'
    source_checkpoint=ROOT/'outputs/gfr_sac_demo_paired_gpu_20261126/bc/sac_060000.pt'
    originals={m['seed']:m for m in json.loads((j1/'results.json').read_text())['models'] if m['update']==3000}
    baselines={m['seed']:m for m in json.loads((j4/'results.json').read_text())['models'] if m['group']=='A_tie_continuity'}
    deps=json.loads((j4/'protocol.json').read_text())['sources'];deps.update(json.loads((j5/'protocol.json').read_text())['sources'])
    deps.update({str(p):sha(p) for p in [Path(__file__).resolve(),j4/'results.json',j5/'interpretation.json',source_checkpoint]})
    for seed in SEEDS:deps[str(j4/f'sets_seed{seed}.npz')]=sha(j4/f'sets_seed{seed}.npz')
    assert all(sha(p)==h for p,h in deps.items())
    jobs_all=json.loads((ROOT/'outputs/gfr_foresight_n0_20261126/states.json').read_text())
    jobs=[j for j in jobs_all if j['split']=='development'];forbidden={j['record']['case'] for j in jobs_all if j['split']!='development'}
    records={r['case']:r for r in json.loads((ROOT/'outputs/gfr_shared_distill_gpu_20261126/dataset/train.json').read_text())['records']}
    with np.load(j1/'dataset.npz') as d:old={k:d[k].copy() for k in d.files}
    old_meta=json.loads((j1/'dataset_metadata.json').read_text())
    dump(out/'protocol.json',dict(stage='J5-1B',seeds=SEEDS,original_actor=str(source_checkpoint),
        numerical_band_m=NUMERIC_M,additional_robust_margin_m=ROBUST_M,teacher_endpoint_requirement_m=DELTA_M,
        margin_interpretation='Fixed engineering diagnostic settings, not hardware calibration bounds; acceptance stays5mm',
        lambda_previous=LAMBDA_PREVIOUS,lambda_original_actor=LAMBDA_ACTOR,
        teacher='same recorded feasible pool, current original-proposal active endpoint pair; eligible g>=delta then minimize continuity/preservation cost',
        fallback='exact saved J4-A label if normal unreliable or no eligible candidate; no new action search',
        normal_qualification='FD3eps variation<1%; analytic relative<5%,angle<5deg;stable winning vertex at source and selected action',
        dataset='exact J4 per-seed J3-C states:61 old repairs plus2 existing own failures; preserve states and targets unchanged',
        heldout='30 states untouched;66 J5-0b states NOT added',
        preflight_gate='all B labels direct accepted; at least4/61 old labels changed per seed; at least90% repair source normals reliable; freeze settings before inspection',
        training='restore paired seed-specific J1update3000 Actor+Adam+RNG;3000updates;128repair+128preserve;case-balanced;equal MSE;CUDA',
        baseline='bitwise reproduce J4-A seed11 before B training; reuse other frozen paired A results',
        success_levels='any hard250-step completion with original8 preserved is development progress; reproducible if>=2seeds; otherwise report paired progress or regression',
        stop='one fixed-budget round; no retuning, auxiliary networks, Critic, field loss or aggregation',sources=deps))
    original=FrozenActor(source_checkpoint);prepared={};audits=[];cache={}
    for seed in SEEDS:
        with np.load(j3/f'seed_{seed}/C/dataset.npz') as d:arrays={k:d[k].copy() for k in d.files}
        meta=json.loads((j3/f'seed_{seed}/C/dataset_metadata.json').read_text())
        assert not forbidden&{m['case'] for m in meta}
        ids=np.flatnonzero(arrays['repair'])
        with np.load(j4/f'sets_seed{seed}.npz') as d:a_targets=d['continuity_targets'].copy()
        candidates=get_candidates(j1,j3,arrays,meta,len(old['repair']),seed)
        target=a_targets.copy();rows=[];env=None;active=None
        try:
            for i in ids:
                status(phase='fixed_pool_teacher_preflight',seed=seed,sample=int(i),training_started=False)
                case=meta[int(i)]['case'];key=(case,arrays['states'][i].tobytes(),a_targets[i].tobytes())
                if key not in cache:
                    if case!=active:
                        if env is not None:env.close()
                        env=make_env(records[case]);active=case
                    obs=unpack_state(env,arrays['states'][i]);np.testing.assert_allclose(obs,arrays['observations'][i],atol=1e-6,rtol=0)
                    cache[key]=relabel(env,arrays['states'][i],candidates[int(i)],a_targets[i],original,obs)
                row=copy.deepcopy(cache[key]);row.update(index=int(i),case=case,old_repair=bool(i<len(old['repair'])))
                rows.append(row);target[i]=np.asarray(row['label'],np.float32)
            np.testing.assert_array_equal(target[~arrays['repair']],a_targets[~arrays['repair']])
        finally:
            if env is not None:env.close()
        oldrows=[r for r in rows if r['old_repair']]
        summary=dict(seed=seed,repair_states=len(ids),old_repair_states=len(oldrows),
            changed=sum(r['changed'] for r in rows),old_changed=sum(r['changed'] for r in oldrows),
            reliable_normals=sum(r['normal']['reliable'] for r in rows),fallbacks=sum(r['fallback'] is not None for r in rows),
            all_labels_direct_accepted=all(r['full_checker_passed'] for r in rows),
            A_mean_distance_previous=float(np.mean([r['A_distance_previous'] for r in rows])),
            B_mean_distance_previous=float(np.mean([r['B_distance_previous'] for r in rows])),
            A_mean_endpoint_pair_margin_m=float(np.mean([r['A']['g_m'] for r in rows])),
            B_mean_endpoint_pair_margin_m=float(np.mean([r['B']['g_m'] for r in rows])),
            A_meets_interior=sum(r['A']['meets_interior'] for r in rows),B_meets_interior=sum(r['B']['meets_interior'] for r in rows))
        summary['passed']=bool(summary['all_labels_direct_accepted'] and summary['old_changed']>=4
            and summary['reliable_normals']/len(ids)>=.9)
        dump(out/f'teacher_seed{seed}.json',dict(summary=summary,rows=rows))
        dump(out/f'input_audit_seed{seed}.json',input_audit(arrays,meta,ids,rows,original.actor.scale.detach().cpu().numpy()))
        np.savez_compressed(out/f'targets_seed{seed}.npz',repair_indices=ids,A=a_targets,B=target)
        audits.append(summary);prepared[seed]=(arrays,meta,ids,a_targets,target)
    assert original.unchanged();passed=all(a['passed'] for a in audits)
    dump(out/'preflight.json',dict(passed=passed,by_seed=audits,trained=False))
    if not passed:
        assert all(sha(p)==h for p,h in deps.items())
        dump(out/'status.json',dict(phase='stopped_preflight_gate',execution_completed=True,teacher_gate_passed=False,
            actor_trained=False,heldout_queried=False,elapsed_s=time.monotonic()-start))
        return
    # Use exactly the existing training function's single-label MSE branch.
    # The branch name is an internal loss selector, not the experimental label.
    arr,meta,ids,a_targets,b_targets=prepared[11]
    directory=out/'A_reproduction_seed11';directory.mkdir()
    net,checkpoint=train(directory,originals[11]['checkpoint'],arr,meta,ids,a_targets,{},'A_tie_continuity',status)
    expected=FrozenActor(baselines[11]['checkpoint'])
    identical=all(torch.equal(v,expected.actor.state_dict()[k]) for k,v in net.state_dict().items())
    dump(out/'baseline_reproduction.json',dict(bitwise_identical=identical,checkpoint=str(checkpoint)))
    assert identical,'Paired A reproduction failed';del net,expected
    results=[]
    for seed in SEEDS:
        arrays,meta,ids,a_targets,b_targets=prepared[seed]
        baseline=copy.deepcopy(baselines[seed]);baseline.update(group='A_J4',reused=True);results.append(baseline)
        label=f'J5_1B_seed{seed}';directory=out/label;directory.mkdir()
        net,checkpoint=train(directory,originals[seed]['checkpoint'],arrays,meta,ids,b_targets,{},'A_tie_continuity',status)
        dump(directory/'experiment.json',dict(experimental_group='J5_1B',loss_branch='single-label MSE',
            teacher_targets_sha256=sha(out/f'targets_seed{seed}.npz'),fixed_data_sha256=sha(j3/f'seed_{seed}/C/dataset.npz')))
        report=evaluate(out,Policy(net),jobs,status,label)
        report['old_fitting']=fitting_audit(out,Policy(net),old,old_meta,records,status,label)
        report['all_repair_fitting']=repair_audit(out,Policy(net),arrays,meta,ids,records,label)
        report.update(seed=seed,group='B_boundary_teacher',checkpoint=str(checkpoint),checkpoint_sha256=sha(checkpoint),
            action_variation=motion_summary(out/'evaluations'/label),reused=False)
        results.append(report);dump(out/'results.partial.json',results);del net
    b=[r for r in results if r['group']=='B_boundary_teacher']
    meaningful=sum(r['difficult_completed']>=1 and r['retained_original_successes']==8 for r in b)
    assert all(sha(p)==h for p,h in deps.items())
    dump(out/'results.json',dict(models=results,preflight=audits,meaningful_seeds=meaningful,
        development_progress=meaningful>0,reproducible_development_progress=meaningful>=2,
        heldout_queried=False,source_unchanged=True))
    dump(out/'status.json',dict(phase='completed_J5_1B',execution_completed=True,actor_trained=True,
        seeds=3,meaningful_seeds=meaningful,heldout_queried=False,elapsed_s=time.monotonic()-start))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True)
    args=p.parse_args()
    try:run(args)
    except Exception:
        if args.output.exists():
            dump(args.output/'error.json',dict(traceback=traceback.format_exc()))
            dump(args.output/'status.json',dict(phase='stopped_error',execution_completed=False))
        raise
