"""Freeze an installation-separated replay dataset for original HIL-SERL Critic."""
import hashlib
import json
from pathlib import Path
import numpy as np

ROOT=Path(__file__).resolve().parents[2]
OUT=ROOT/'outputs/gfr_native_hilserl_critic_qualification_20261128'
SOURCE=ROOT/'outputs/gfr_teacher_feedback_parallel_100k_gpu_20261128/teacher_run/seed_11/dynamic_teacher'
DEMOS=ROOT/'outputs/gfr_sac_demo_paired_gpu_20261126/demonstrations'
KEYS=('observations','actions','rewards','next_observations','terminals')
FIT={'train_01','train_03','train_05'}
VAL={'train_00','train_02','train_04'}


def main():
    OUT.mkdir(exist_ok=True)
    replay=SOURCE/'replay_020000.npz'
    proto=json.loads((SOURCE.parents[1]/'protocol.json').read_text())
    cases=proto['training_cases']
    actual_cases=[]; teacher_cases=[]; online_cases=[]; source_rows=[]
    current=None; previous=0
    for line in (SOURCE/'worker_0.jsonl').open():
        row=json.loads(line)
        if row['event']=='reset':
            count=min(row['proposal'],20000)
            if current is not None:
                actual_cases.extend([current]*(count-previous))
            current=row['case']; previous=count
            if row['proposal']>=20000:break
        if row['event']=='transition' and row['proposal']<=20000 and row['intervention']:
            source_rows.append(row)
            teacher_cases.append(row['case'])
    if len(actual_cases)<20000:
        actual_cases.extend([current]*(20000-len(actual_cases)))
    shadow_proposals={r['proposal'] for r in source_rows}
    for p,case in enumerate(actual_cases,1):
        online_cases.append(case)
        if p in shadow_proposals: online_cases.append(case)
    prior_cases=[];files=[replay]
    for case in cases:
        path=DEMOS/(case.replace('/','__')+'.npz');files.append(path)
        with np.load(path) as d: prior_cases.extend([case]*len(d['actions']))
    prior_cases.extend(teacher_cases)
    payload={}; counts={}
    with np.load(replay) as data:
        for label,names in [('prior',prior_cases),('online',online_cases)]:
            assert len(names)==len(data[label+'_actions'])
            names=np.asarray(names)
            for split,installs in [('fit',FIT),('validation',VAL)]:
                mask=np.array([c.split('/')[0] in installs for c in names])
                counts[split+'_'+label]=dict(rows=int(mask.sum()),cases=sorted(set(names[mask])))
                for k in KEYS:payload[split+'_'+label+'_'+k]=data[label+'_'+k][mask]
                payload[split+'_'+label+'_cases']=names[mask]
    # Exact terminal audit of the original 60k-success/120k-failure trajectories.
    path=ROOT/'outputs/gfr_critic_repair_baseline_gpu_20261127/dataset.json';files.append(path)
    primary=json.loads(path.read_text())['primary']
    assert all(r['kind']=='reject' and r['target'] < -9 for r in primary)
    payload['regression_observations']=np.asarray([r['obs'] for r in primary],np.float32)
    payload['regression_actions']=np.asarray([r['action'] for r in primary],np.float32)
    payload['regression_rewards']=np.asarray([r['target'] for r in primary],np.float32)
    np.savez_compressed(OUT/'dataset.npz',**payload)
    (OUT/'dataset_manifest.json').write_text(json.dumps(dict(source_step=20000,
        fit_installations=sorted(FIT),validation_installations=sorted(VAL),counts=counts,
        regression_exact_terminal_rows=len(primary),heldout30_used=False,
        sources={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in files},
        note='No old Q or soft-return labels reused. Only actual transitions and exact terminal rewards.'),indent=2)+'\n')
    (OUT/'candidate_states.json').write_text(json.dumps(source_rows,indent=2)+'\n')
    print(json.dumps(counts),flush=True)


if __name__=='__main__':main()
