"""Summarize frozen critic audit without conflating Q bias and gradient harm."""
import argparse
import json
from pathlib import Path

import numpy as np

from tools.gfr1_remount_evaluate import dump,sha,ROOT
from tools.gfr15_critic_alignment import build_states,FrozenSAC
from tools.gfr13_boundary_qualification import candidate,fd_gradient
from tools.gfr1_clearance_variants import pair_distances
from tools.gfr2_teacher import make_env
from tools.gfr3_demo_transitions import unpack_state,pack_state
from tools.gfr1_train_direct_only import install_guards
from tools.gfr4_common import require_memory_limit


def run(root):
    require_memory_limit();install_guards()
    result=json.loads((root/'results.json').read_text());groups=[];states=[]
    for checkpoint in (60000,120000):
        audits=[json.loads((root/c['state']/f'audit_{checkpoint}.json').read_text())
                for c in result['cases'] if c['checkpoint']==checkpoint]
        gradient_summary=[]
        for anchor in ('actor_mean','feasible_margin','recorded_rejection'):
            for size in (.001,.01,.05,.1):
                for direction in ('Q_ascent','Q_descent','clearance_ascent'):
                    rows=[r for a in audits for r in a['gradients']
                          if r['anchor']==anchor and r['size']==size and r['direction']==direction]
                    gradient_summary.append(dict(anchor=anchor,size=size,direction=direction,cases=len(rows),
                        initially_feasible=sum(r['initial_feasible'] for r in rows),
                        feasible_after=sum(r['feasible'] for r in rows),
                        feasible_to_rejected=sum(r['initial_feasible'] and not r['feasible'] for r in rows),
                        rejected_to_feasible=sum(not r['initial_feasible'] and r['feasible'] for r in rows),
                        clearance_decreased=sum(r['clearance_m']<r['initial_clearance_m']-1e-9 for r in rows),
                        q_increased=sum(r['q_after']>r['q_before']+1e-6 for r in rows)))
        separated=[r for a in audits for r in a['ranking'] if r['diagnostic_separated']]
        qerror=[]
        for a in audits:
            for r in a['rollouts']:
                if r['all_terminated']:qerror.append(abs(r['q']-r['mean_soft_return']))
            rejects=[r for r in a['candidate_q'] if not r['feasible']]
            feasible=[r for r in a['candidate_q'] if r['feasible']]
            best_reject=max(min(r['q1'],r['q2']) for r in rejects)
            best_feasible=max(min(r['q1'],r['q2']) for r in feasible)
            rejected=next(r for r in a['rollouts'] if 'recorded_rejection' in r['names'])
            comparisons=[]
            for r in a['rollouts']:
                if not r['feasible'] or not r['all_terminated']:continue
                diff=np.asarray(r['returns'])-rejected['returns'];mean=float(diff.mean())
                se=float(diff.std(ddof=1)/np.sqrt(len(diff)))
                comparisons.append(dict(candidate=r['index'],names=r['names'],
                    return_advantage_over_reject=mean,paired_se=se,
                    positive_advantage_diagnostic=mean>max(2*se,1e-4),
                    critic_prefers_reject=rejected['q']>r['q'],q_advantage_over_reject=r['q']-rejected['q']))
            states.append(dict(state=a['state'],checkpoint=checkpoint,terminal_q_bias=a['terminal_q_bias'],
                terminal_q_mae=a['terminal_q_mae'],terminal_q_range=a['terminal_q_range'],
                critic_max_feasible=a['critic_max_feasible'],best_feasible_q=best_feasible,best_rejected_q=best_reject,
                comparisons=comparisons,censored_rollouts=sum(r['censored'] for r in a['rollouts']),
                selected_candidates=len(a['rollouts']),rollouts=a['rollouts']))
        groups.append(dict(checkpoint=checkpoint,states=len(audits),
            critic_max_rejected_states=sum(not a['critic_max_feasible'] for a in audits),
            mean_per_state_terminal_mae=float(np.mean([a['terminal_q_mae'] for a in audits])),
            mean_per_state_terminal_bias=float(np.mean([a['terminal_q_bias'] for a in audits])),
            completed_candidate_return_estimates=len(qerror),completed_candidate_q_mae=float(np.mean(qerror)) if qerror else None,
            censored_episodes=sum(r['censored'] for a in audits for r in a['rollouts']),
            mc_episodes=sum(8*len(a['rollouts']) for a in audits),
            separated_pairs=len(separated),discordant_pairs=sum(not r['same_order'] for r in separated),
            pair_scope='2 paired standard errors is a diagnostic threshold with8samples, not a formal statistical significance claim; within-state pairs are dependent',
            gradients=gradient_summary))
    # Swept minima can be pinned by the common start. Re-evaluate the saved
    # gradient probes with endpoint-pair g before interpreting direction quality.
    jobs,_=build_states();jobs={j['id']:j for j in jobs};geometry=[];optimizations=[]
    for checkpoint in (60000,120000):
        learner=FrozenSAC(ROOT/f'outputs/gfr_sac_demo_paired_gpu_20261126/bc/sac_{checkpoint:06d}.pt')
        for name,job in jobs.items():
            audit=json.loads((root/name/f'audit_{checkpoint}.json').read_text())
            env=make_env(job['record'])
            try:
                obs=unpack_state(env,job['state']);before=pack_state(env)
                anchors={'actor_mean':learner.act(obs)[0],
                    'feasible_margin':np.asarray(audit['candidate_q'][audit['selected']['margin_feasible']]['action'],np.float32),
                    'recorded_rejection':np.asarray(job['rejected_action'],np.float32)}
                for label,anchor in anchors.items():
                    c=candidate(env,anchor);dist=pair_distances(env.checker,c['x_next'],c['q_next'])
                    pair=int(np.argmin(dist));g0=float(dist[pair]-env.d_safe)
                    grad=learner.gradient(obs,anchor)
                    normal,_=fd_gradient(env,np.clip(anchor,-.999,.999),pair,3e-4)
                    denominator=float(np.linalg.norm(grad)*np.linalg.norm(normal))
                    cosine=float(grad@normal/denominator) if denominator>1e-15 else None
                    probes=[]
                    for r in audit['gradients']:
                        if r['anchor']!=label:continue
                        cc=candidate(env,r['action']);dd=pair_distances(env.checker,cc['x_next'],cc['q_next'])
                        probes.append(dict(direction=r['direction'],size=r['size'],feasible=r['feasible'],
                            endpoint_pair_change_m=float(dd[pair]-env.d_safe-g0),
                            endpoint_min_change_m=float(dd.min()-dist.min()),q_change=r['q_after']-r['q_before']))
                    geometry.append(dict(state=name,checkpoint=checkpoint,anchor=label,initial_feasible=bool(c['feasible']),
                        active_pair=pair,initial_g_m=g0,q_gradient=grad.tolist(),g_gradient=normal.tolist(),
                        q_gradient_vs_clearance_cosine=cosine,probes=probes))
                for label in ('actor_mean','feasible_margin'):
                    action=anchors[label].copy();trace=[];stop='step_budget'
                    for iteration in range(26):
                        value=float(learner.values(obs,[action]).min());checked=candidate(env,action)
                        trace.append(dict(iteration=iteration,action=action.tolist(),q=value,
                            feasible=bool(checked['feasible']),clearance_m=float(checked['d_actual_m'])))
                        if iteration==25:break
                        grad=learner.gradient(obs,action);norm=np.linalg.norm(grad)
                        if norm<1e-10:stop='small_gradient';break
                        accepted=None
                        for j in range(10):
                            proposed=np.clip(action+(.02/2**j)*grad/norm,-1,1).astype(np.float32)
                            qnew=float(learner.values(obs,[proposed]).min())
                            if qnew>value+1e-6:accepted=proposed;break
                        if accepted is None:stop='no_increasing_step_found';break
                        action=accepted
                    optimizations.append(dict(state=name,checkpoint=checkpoint,anchor=label,stop=stop,trace=trace,
                        initial_feasible=trace[0]['feasible'],final_feasible=trace[-1]['feasible'],
                        any_feasible=any(r['feasible'] for r in trace),q_gain=trace[-1]['q']-trace[0]['q']))
                np.testing.assert_array_equal(pack_state(env),before)
            finally:env.close()
        assert learner.unchanged()
    dump(root/'gradient_endpoint_audit.json',dict(rows=geometry,
        scope='Original saved action probes; adds endpoint diagnostics only. Feasibility still original full checker; no updates or new policy.'))
    dump(root/'static_q_ascent.json',dict(max_steps=25,initial_step=.02,backtracking_levels=10,
        minimum_q_increase=1e-6,cases=optimizations,
        scope='Frozen-state action optimization only; not Actor training, trajectory execution or a global-optimum certificate.'))
    interpretation=dict(groups=groups,states=states,gradient_geometry=geometry,
        static_optimization=[{k:v for k,v in r.items() if k!='trace'} for r in optimizations],
        buffer_audit=json.loads((root/'buffer_audit.json').read_text()),
        source_sha256=sha(__file__),weights_unchanged=True,no_training=True,
        conclusions_scope=['Terminal errors directly test an exact target.',
            'Nonterminal comparisons use own frozen stochastic policy and SAC entropy convention; censored episodes are not completed returns.',
            'Action-space Q ascent isolates the critic component; it cannot establish causality for the full60k-to120k SAC update.',
            'No cross-installation holdout or30-state qualification holdout used.'])
    dump(root/'interpretation.json',interpretation)
    print(json.dumps([{k:v for k,v in g.items() if k!='gradients'} for g in groups],indent=2))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--root',type=Path,required=True)
    run(p.parse_args().root.resolve())
