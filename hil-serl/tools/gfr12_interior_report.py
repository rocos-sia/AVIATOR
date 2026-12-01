"""J5-0 report and fixed-right-action local boundary traces, no training."""
import argparse
import json
from pathlib import Path

import numpy as np

from tools.gfr12_interior_diagnosis import Oracle,ray_crossings
from tools.gfr2_teacher import make_env
from tools.gfr1_train_direct_only import install_guards
from tools.gfr1_remount_evaluate import ROOT,dump,sha
from tools.gfr4_common import require_memory_limit


def run(root):
    require_memory_limit();install_guards()
    result=json.loads((root/'results.json').read_text())
    source=ROOT/'outputs/gfr_feasible_set_ablation_gpu_20261127'
    j3=ROOT/'outputs/gfr_student_aggregation_gpu_20261127'
    source_result=json.loads((source/'results.json').read_text())
    models={m['seed']:m for m in source_result['models'] if m['group']=='A_tie_continuity'}
    jobs={s['id']:s for s in json.loads((ROOT/'outputs/gfr_foresight_n0_20261126/states.json').read_text()) if s['id'] in ('s008','s009')}
    out=root/'boundary_motion';out.mkdir(exist_ok=False)
    dump(out/'protocol.json',dict(scope='last11 actual states, hold right candidate action at final proposal; search local left-action boundary',
        interpretation='conditional one-dimensional section, not a global feasible-set model or proof of monotonicity',
        teacher_probe='identify the constraint and direction limiting sampled teacher-label radius',source_sha256=sha(__file__)))
    traces=[];labels=[]
    for case in result['cases']:
        seed=case['seed'];sid=case['state'];name=f'seed{seed}_{sid}';model=models[seed]
        episode=json.loads((source/'evaluations'/model['model']/f'{sid}.json').read_text())
        fixed_right=episode['rows'][-1]['action'][1]
        env=make_env(jobs[sid]['record']);rows=[]
        try:
            for row in episode['rows'][-11:]:
                oracle=Oracle(env,row['state_before'],lambda count:None)
                candidate=np.asarray([row['action'][0],fixed_right],np.float32)
                check=oracle.ask(candidate)
                angle=0. if check['feasible'] else np.pi
                crossing=ray_crossings(oracle,candidate,[angle]);hit=crossing['nearest_found']
                summary=dict(step=row['step'],actual_action=row['action'],actual_accepted=row['passed'],
                    fixed_right=fixed_right,fixed_right_candidate_feasible=check['feasible'],
                    fixed_right_candidate_reasons=check['reasons'],boundary_found=hit is not None)
                if hit:
                    midpoint=(np.asarray(hit['same_action'])+np.asarray(hit['opposite_action']))/2
                    rejected=hit['opposite_action'] if check['feasible'] else hit['same_action']
                    summary.update(left_boundary=float(midpoint[0]),bracket_width=hit['opposite_distance']-hit['same_distance'],
                        rejected_endpoint_reasons=oracle.ask(rejected)['reasons'],
                        boundary_minus_actual_left=float(midpoint[0]-row['action'][0]))
                rows.append(summary)
            dump(out/f'{name}.json',rows);traces.append(dict(seed=seed,state=sid,rows=rows))
            comparison=json.loads((root/name/'saved_teacher_comparison.json').read_text())
            with np.load(j3/f'seed_{seed}/C/dataset.npz') as data:state=data['states'][comparison['sample_index']].copy()
            oracle=Oracle(env,state,lambda count:None);teacher={}
            for label,details in comparison['labels'].items():
                nearest=details['nearest_found'];direction=None if nearest is None else nearest['angle']
                directions={}
                for ray in details['rays']:
                    if not ray['opposite_found']:continue
                    directions[str(round(ray['angle'],6))]=dict(distance=ray['opposite_distance'],
                        reasons=oracle.ask(ray['opposite_action'])['reasons'])
                teacher[label]=dict(action=details['center_action'],sampled_radius=details['signed_distance_estimate'],
                    limiting_angle_rad=direction,limiting_reasons=None if nearest is None else oracle.ask(nearest['opposite_action'])['reasons'],
                    directional_crossings=directions)
            labels.append(dict(seed=seed,state=sid,training_sample=comparison['sample_index'],labels=teacher))
        finally:env.close()
    dump(root/'interpretation.json',dict(cases=result['cases'],boundary_motion=traces,teacher_radius_limiters=labels,
        no_training=True,no_continuous_field_qualification=True,
        caveats=['Distances are directional witness estimates, not certified global distances.',
                 'Sampled interior disks use delta=.05 inside action bounds; they do not certify a continuous ball.',
                 'One-action replacements followed by the frozen Actor are assisted diagnostic trajectories.',
                 'Clearance differences are calculations in the frozen geometry, not measured real-world errors.']))
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(2,3,figsize=(12,7),layout='constrained')
    for trace in traces:
        ax=axes[0 if trace['state']=='s008' else 1,[11,23,37].index(trace['seed'])]
        rows=trace['rows'];steps=[r['step'] for r in rows]
        ax.plot(steps,[r['actual_action'][0] for r in rows],'-o',ms=3,label='Actor left action')
        ax.plot(steps,[r.get('left_boundary',np.nan) for r in rows],'--',label='Local boundary; fixed right')
        ax.set(title=f"{trace['state']} / seed {trace['seed']}",xlabel='Control attempt index (zero-based)',ylabel='Normalized left action')
        ax.grid(alpha=.2)
    axes[0,0].legend(fontsize=8)
    fig.suptitle('Last accepted steps and first rejection: local feasibility boundary')
    fig.savefig(root/'boundary_motion.png',dpi=160);plt.close(fig)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--root',type=Path,required=True)
    run(p.parse_args().root.resolve())
