"""Summarize J5-0b and causal stale/extrapolated local plane diagnostics."""
import argparse
import json
from pathlib import Path

import numpy as np

from tools.gfr13_boundary_qualification import metrics,endpoint,fd_gradient,candidate
from tools.gfr1_remount_evaluate import dump,sha,ROOT
from tools.gfr2_teacher import make_env
from tools.gfr3_demo_transitions import unpack_state,pack_state
from tools.gfr1_train_direct_only import install_guards
from tools.gfr4_common import require_memory_limit


def run(root):
    require_memory_limit();install_guards()
    results=json.loads((root/'results.json').read_text());cases=[];allstates=[];temporal=[]
    for case in results['cases']:
        directory=root/f"seed{case['seed']}_{case['state']}"
        states=[json.loads(p.read_text()) for p in sorted(directory.glob('state_*.json'))]
        allstates.extend(states)
        causal=[]
        for lag in (1,3,5):
            for i in range(lag+1,len(states)):
                previous,older,current=states[i-lag],states[i-lag-1],states[i]
                def plane(s):
                    gradient=np.asarray(s['fit_gradient'])
                    return np.r_[s['fit_intercept']-gradient@np.asarray(s['boundary']['center']),gradient]
                extrapolated=plane(previous)+lag*(plane(previous)-plane(older))
                row=metrics(current['validation_samples'],[0,0],extrapolated[0],extrapolated[1:])
                row.update(lag=lag,from_step=previous['step'],to_step=current['step'],
                    actual_actor_accepted=current['actual_accepted'],
                    actual_actor_predicted_accept=bool(extrapolated[0]+extrapolated[1:]@np.asarray(current['raw_action'])>=-1e-9))
                causal.append(row)
        dump(directory/'causal_linear_extrapolation.json',dict(
            method='coefficient extrapolation from two past local planes only, no current/future labels',rows=causal))
        temporal.extend(dict(seed=case['seed'],state=case['state'],method='stale',**r) for r in case['prediction'])
        temporal.extend(dict(seed=case['seed'],state=case['state'],method='extrapolation',**r) for r in causal)
        last=states[-1];errors=last['integration_sensitivity']
        previous=states[-2]
        def evaluate(s,a):
            return float(s['fit_intercept']+(np.asarray(a)-s['boundary']['center'])@np.asarray(s['fit_gradient']))
        old_value=evaluate(previous,previous['raw_action'])
        carried_value=evaluate(last,previous['raw_action'])
        new_value=evaluate(last,last['raw_action'])
        summary=dict(seed=case['seed'],state=case['state'],local_pass=sum(s['local_gate'] for s in states),
            total=len(states),final_pair=last['pair'],final_vertex=last['vertex'],
            all_local_pairs=sorted(set(p for s in states for p in s['endpoint_pairs_in_grid'])),
            all_local_vertices=sorted(set(p for s in states for p in s['vertices_in_grid'])),
            max_fit_error_m=max(s['validation']['max_abs_g_error_m'] for s in states),
            max_first_order_relative_error=max(s['first_order_relative_error'] for s in states),
            max_normal_angle_deg=max(s['fit_angle_deg'] for s in states),
            max_refinement_shift=max(s['boundary']['refinement_shift'] for s in states),
            max_integrator_change_m=max(abs(r['endpoint_difference_m']) for r in errors),
            original_actor_clearance_shortfall_m=-next(r['endpoint_g'] for r in errors if r['action']=='actor' and r['substeps']==1),
            refined_actor_clearance_shortfall_m=-next(r['endpoint_g'] for r in errors if r['action']=='actor' and r['substeps']==4),
            final_response_decomposition=dict(previous_g_m=old_value,carried_action_current_g_m=carried_value,
                current_g_m=new_value,state_change_effect_m=carried_value-old_value,
                action_change_effect_m=new_value-carried_value,
                meaning='local fitted endpoint-pair g; algebraic state/action decomposition, not causal percentages'),
            previous_plane_failure_prediction=[r for r in case['prediction'] if r['lag']==1 and r['to_step']==last['step']][0],
            extrapolated_failure_prediction=[r for r in causal if r['lag']==1 and r['to_step']==last['step']][0])
        cases.append(summary)
    obs=[r for s in allstates for r in s['observation_reconstruction']]
    precision_by_type={}
    for index,label in enumerate(('actual_actor','boundary','sampled_inside')):
        subset=[s['observation_reconstruction'][index] for s in allstates]
        precision_by_type[label]=dict(samples=len(subset),
            max_clearance_error_m=max(abs(r['clearance_error_m']) for r in subset),
            acceptance_disagreements=sum(not r['acceptance_agreement'] for r in subset))
    aggregates=[]
    for method in ('stale','extrapolation'):
        for lag in (1,3,5):
            rows=[r for r in temporal if r['method']==method and r['lag']==lag]
            aggregates.append(dict(method=method,lag=lag,pairs=len(rows),
                n=sum(r['n'] for r in rows),false_accept=sum(r['false_accept'] for r in rows),
                false_reject=sum(r['false_reject'] for r in rows),
                false_accept_away=sum(r['false_accept_away'] for r in rows),
                false_reject_away=sum(r['false_reject_away'] for r in rows),
                max_abs_error_m=max(r['max_abs_g_error_m'] for r in rows),
                final_failure_missed=sum(not r['actual_actor_accepted'] and r['actual_actor_predicted_accept'] for r in rows)))
    paired_temporal=[]
    for lag in (1,3,5):
        keys={(r['seed'],r['state'],r['from_step'],r['to_step']) for r in temporal
              if r['method']=='extrapolation' and r['lag']==lag}
        for method in ('stale','extrapolation'):
            rows=[r for r in temporal if r['method']==method and r['lag']==lag
                  and (r['seed'],r['state'],r['from_step'],r['to_step']) in keys]
            paired_temporal.append(dict(method=method,lag=lag,pairs=len(rows),n=sum(r['n'] for r in rows),
                false_accept=sum(r['false_accept'] for r in rows),false_reject=sum(r['false_reject'] for r in rows),
                max_abs_error_m=max(r['max_abs_g_error_m'] for r in rows),
                final_failure_missed=sum(not r['actual_actor_accepted'] and r['actual_actor_predicted_accept'] for r in rows)))
    # A diagnostic plane centered on a searched boundary is not automatically
    # valid at the rejected Actor, which can lie outside the +/-.08 fit window.
    # Check the full actor-to-boundary segment independently before interpreting
    # a directional teacher. This is NOT executed or counted as policy success.
    probes=[]
    jobs={s['id']:s for s in json.loads((ROOT/'outputs/gfr_foresight_n0_20261126/states.json').read_text()) if s['id'] in ('s008','s009')}
    source=ROOT/'outputs/gfr_feasible_set_ablation_gpu_20261127'
    for case in cases:
        name=f"J4_A_tie_continuity_seed{case['seed']}"
        episode=json.loads((source/'evaluations'/name/f"{case['state']}.json").read_text())
        row=episode['rows'][-1];env=make_env(jobs[case['state']]['record'])
        try:
            unpack_state(env,row['state_before']);before=pack_state(env)
            raw=np.asarray(row['action'],np.float32);pair=case['final_pair']
            g,_=endpoint(env,raw,pair);grad,_=fd_gradient(env,raw,pair,3e-4)
            normal=grad/np.linalg.norm(grad)
            boundary=raw+((-1e-9-g)/np.linalg.norm(grad))*normal
            interior=boundary+.02*normal
            if np.max(np.abs(interior))>1:raise AssertionError('Directional probe left action domain')
            along=[]
            for t in np.linspace(0,1,21):
                a=raw+t*(interior-raw);actual,c=endpoint(env,a,pair)
                along.append(dict(fraction=float(t),actual_g=actual,predicted_g=float(g+grad@(a-raw)),
                    feasible=bool(c['feasible'])))
            probe=dict(seed=case['seed'],state=case['state'],raw_g=g,raw_gradient=grad.tolist(),
                predicted_boundary=boundary.tolist(),interior_action=interior.tolist(),
                actual_interior_feasible=bool(candidate(env,interior)['feasible']),
                max_segment_model_error_m=max(abs(r['actual_g']-r['predicted_g']) for r in along),
                samples=along,scope='one offline derivative-based proposal; no execution or learned-policy success')
            np.testing.assert_array_equal(pack_state(env),before);probes.append(probe)
        finally:env.close()
    dump(root/'directional_probes.json',dict(source_sha256=sha(__file__),interior_action_offset=.02,
        margin_scope='normalized action distance along the local normal, not meters',cases=probes))
    interpretation=dict(cases=cases,states=len(allstates),qualified=sum(s['local_gate'] for s in allstates),
        validation_points=sum(s['validation']['n'] for s in allstates),
        current_fit_false_accept=sum(s['validation']['false_accept'] for s in allstates),
        current_fit_false_reject=sum(s['validation']['false_reject'] for s in allstates),
        endpoint_checker_disagreements=sum(s['validation']['endpoint_vs_checker_disagreements'] for s in allstates),
        max_chain_relative_error=max(s['chain_relative_error'] for s in allstates),
        max_fd_relative_spread=max(s['fd_relative_spread'] for s in allstates),
        temporal=aggregates,paired_temporal=paired_temporal,observation_precision=dict(samples=len(obs),
            max_clearance_error_m=max(abs(r['clearance_error_m']) for r in obs),
            max_q_endpoint_error=max(r['q_endpoint_error'] for r in obs),
            acceptance_disagreements=sum(not r['acceptance_agreement'] for r in obs),by_action_type=precision_by_type),
        directional_probes=[{k:v for k,v in p.items() if k!='samples'} for p in probes],
        feature_limits=['Reconstruction retains calibrated kinematics and wall geometry; not an observation-only learned predictor.',
            '128-input installation features encode base-to-wheel and grasps, not explicit wall transforms or active-pair identity.',
            'Only two development segments and three trained seeds; cannot establish unseen-installation sufficiency.',
            'Observation-rounding label differences at exact boundaries are reported separately from physical model error.'],
        scope='local sampled qualifications only; no continuous-region safety certificate, learning or new autonomous success',
        source_sha256=sha(__file__))
    dump(root/'interpretation.json',interpretation)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(2,3,figsize=(12,7),layout='constrained')
    for case in cases:
        rows=[json.loads(p.read_text()) for p in sorted((root/f"seed{case['seed']}_{case['state']}").glob('state_*.json'))]
        ax=axes[0 if case['state']=='s008' else 1,[11,23,37].index(case['seed'])]
        steps=[s['step'] for s in rows]
        ax.plot(steps,[s['raw_action'][0] for s in rows],'-o',ms=3,label='Actor left action')
        ax.plot(steps,[s['boundary']['center'][0] for s in rows],'--',label='Checker boundary at current right')
        stale=[]
        for prev,now in zip(rows,rows[1:]):
            grad=np.asarray(prev['fit_gradient']);center=np.asarray(prev['boundary']['center'])
            value=center[0]-(prev['fit_intercept']+grad[1]*(now['raw_action'][1]-center[1]))/grad[0]
            stale.append(value)
        ax.plot(steps[1:],stale,':',label='Previous-state plane')
        ax.set(title=f"{case['state']} / seed {case['seed']}",xlabel='Control attempt (zero-based)',ylabel='Normalized left action')
        ax.grid(alpha=.2)
    axes[0,0].legend(fontsize=7)
    fig.suptitle('Local boundary is accurate; reusing its old location is a separate test')
    fig.savefig(root/'boundary_qualification.png',dpi=160);plt.close(fig)
    print(json.dumps({k:v for k,v in interpretation.items() if k not in ('cases','feature_limits')}),flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--root',type=Path,required=True)
    run(p.parse_args().root.resolve())
