"""Read-only interpretation of the J5-1B fixed teacher experiment."""
import argparse
import json
from pathlib import Path

import numpy as np

from tools.gfr1_remount_evaluate import dump,sha,ROOT
from tools.gfr4_common import require_memory_limit
from tools.gfr2_teacher import make_env
from tools.gfr3_demo_transitions import unpack_state
from tools.gfr13_boundary_qualification import candidate
from tools.gfr1_clearance_variants import pair_distances
from tools.gfr1_train_direct_only import install_guards


def run(root):
    require_memory_limit();install_guards()
    preflight=json.loads((root/'preflight.json').read_text());summaries=[]
    for seed in (11,23,37):
        data=json.loads((root/f'teacher_seed{seed}.json').read_text());rows=data['rows']
        comparisons=[]
        for row in rows:
            unconstrained=min(row['candidates'],key=lambda c:c['objective'])
            binding=not unconstrained['meets_interior']
            comparisons.append(dict(index=row['index'],case=row['case'],old_repair=row['old_repair'],
                changed=row['changed'],fallback=row['fallback'],margin_binding=binding,
                label_differs_from_unconstrained=not np.array_equal(row['label'],unconstrained['action']),
                A_endpoint_margin_um=row['A']['g_m']*1e6,B_endpoint_margin_um=row['B']['g_m']*1e6,
                A_directional_action_margin=row['A']['directional_action_margin_estimate'],
                B_directional_action_margin=row['B']['directional_action_margin_estimate'],
                A_previous_distance=row['A_distance_previous'],B_previous_distance=row['B_distance_previous']))
        def subset_summary(subset):
            return dict(states=len(subset),changed=sum(r['changed'] for r in subset),
                margin_binding=sum(r['margin_binding'] for r in subset),
                labels_differ_from_unconstrained=sum(r['label_differs_from_unconstrained'] for r in subset),
                A_margin_um_range=[min(r['A_endpoint_margin_um'] for r in subset),max(r['A_endpoint_margin_um'] for r in subset)],
                B_margin_um_range=[min(r['B_endpoint_margin_um'] for r in subset),max(r['B_endpoint_margin_um'] for r in subset)])
        reasons={}
        for row in rows:
            if row['fallback']:reasons[row['fallback']]=reasons.get(row['fallback'],0)+1
        summaries.append(dict(seed=seed,preflight=data['summary'],old=subset_summary([r for r in comparisons if r['old_repair']]),
            all=subset_summary(comparisons),fallback_reasons=reasons,rows=comparisons))
    result=dict(preflight_passed=preflight['passed'],teacher_summaries=summaries,
        attribution='Changes relative to A can also come from full-feasible-pool selection and original-Actor proximity. Margin-binding audit distinguishes additional interior condition.',
        source_sha256=sha(__file__),heldout_queried=False)
    if (root/'results.json').exists():
        experiment=json.loads((root/'results.json').read_text());models=experiment['models']
        paired=[]
        for seed in (11,23,37):
            a=next(m for m in models if m['seed']==seed and m['group']=='A_J4')
            b=next(m for m in models if m['seed']==seed and m['group']=='B_boundary_teacher')
            rows=[]
            for ar,br in zip(a['rows'],b['rows']):
                assert ar['state']==br['state']
                rows.append(dict(state=ar['state'],A=ar['accepted_steps'],B=br['accepted_steps'],
                    difference=br['accepted_steps']-ar['accepted_steps'],A_completed=ar['completed'],B_completed=br['completed']))
            paired.append(dict(seed=seed,A_hard=a['difficult_completed'],B_hard=b['difficult_completed'],
                A_retained=a['retained_original_successes'],B_retained=b['retained_original_successes'],
                fitting=b['all_repair_fitting'],rows=rows))
        result['paired']=paired;result['meaningful_seeds']=experiment['meaningful_seeds']
        # Compare the saved A/B predictions at the SAME original61 repair
        # states. No new neural inference, label changes or training samples.
        j1=ROOT/'outputs/gfr_local_feasible_bc_gpu_20261127'
        j4=ROOT/'outputs/gfr_feasible_set_ablation_gpu_20261127'
        with np.load(j1/'dataset.npz') as data:states=data['states'].copy()
        metadata=json.loads((j1/'dataset_metadata.json').read_text())
        records={r['case']:r for r in json.loads((ROOT/'outputs/gfr_shared_distill_gpu_20261126/dataset/train.json').read_text())['records']}
        audits=[]
        for seed in (11,23,37):
            teachers=json.loads((root/f'teacher_seed{seed}.json').read_text())['rows']
            teacher={r['index']:r for r in teachers if r['old_repair']}
            aa=json.loads((j4/'evaluations'/f'J4_A_tie_continuity_seed{seed}'/'fitting_audit.json').read_text())['rows']
            bb=json.loads((root/'evaluations'/f'J5_1B_seed{seed}'/'fitting_audit.json').read_text())['rows']
            aa={r['index']:r for r in aa if r['repair']};bb={r['index']:r for r in bb if r['repair']}
            assert set(teacher)==set(aa)==set(bb)
            env=None;active=None;values=[]
            try:
                for i,row in teacher.items():
                    case=metadata[i]['case']
                    if case!=active:
                        if env is not None:env.close()
                        env=make_env(records[case]);active=case
                    unpack_state(env,states[i]);entry=dict(index=i)
                    for label,action in [('A',aa[i]['action']),('B',bb[i]['action'])]:
                        c=candidate(env,action);d=pair_distances(env.checker,c['x_next'],c['q_next'])
                        entry[label]=dict(g_m=float(d[row['normal']['pair']]-env.d_safe),
                            swept_margin_m=float(c['d_actual_m']-env.d_safe),feasible=bool(c['feasible']))
                    values.append(entry)
            finally:
                if env is not None:env.close()
            report=dict(seed=seed,samples=len(values),rows=values)
            for label in ('A','B'):
                g=[r[label]['g_m'] for r in values]
                report[label]=dict(mean_endpoint_pair_margin_um=float(np.mean(g)*1e6),
                    min_endpoint_pair_margin_um=float(np.min(g)*1e6),
                    meets_teacher_margin=sum(x>=20.1e-6 for x in g),feasible=sum(r[label]['feasible'] for r in values))
            audits.append(report)
        dump(root/'same_state_policy_margins.json',dict(cases=audits,scope='61 old training states; not heldout performance'))
        result['same_state_policy_margins']=[{k:v for k,v in r.items() if k!='rows'} for r in audits]
    dump(root/'interpretation.json',result)
    print(json.dumps({k:v for k,v in result.items() if k!='teacher_summaries'},indent=2))
    for s in summaries:print(json.dumps({k:v for k,v in s.items() if k!='rows'}))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--root',type=Path,required=True)
    run(p.parse_args().root.resolve())
