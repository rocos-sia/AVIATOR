"""Run the missing feedback arm concurrently without restarting the live baseline.

The supervisor deliberately imports only the standard library. The original
immutable runner is stopped after fixed_demo/result.json exists, before its
redundant sequential teacher training can proceed beyond initial evaluation.
"""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import time
import traceback

BASE_SERVICE = 'aviator-gfr18-teacher-feedback-100k.service'
TEACHER_SERVICE = 'aviator-gfr19-dynamic-teacher-100k.service'


def read(path):
    try:
        return json.loads(Path(path).read_text())
    except (FileNotFoundError,json.JSONDecodeError):
        return None


def write(path, value):
    path = Path(path)
    tmp = path.with_name(path.name+'.tmp')
    tmp.write_text(json.dumps(value,indent=2)+'\n')
    tmp.replace(path)


def digest(path):
    h=hashlib.sha256()
    with Path(path).open('rb') as f:
        for block in iter(lambda:f.read(1024*1024), b''):h.update(block)
    return h.hexdigest()


def teacher(args):
    import numpy as np
    from tools.gfr18_teacher_feedback_100k import records,DEMOS,train_arm
    from tools.gfr4_common import require_memory_limit
    require_memory_limit()
    root=args.root/'teacher_run'
    root.mkdir(exist_ok=False)
    original=read(args.baseline/'protocol.json')
    preflight=read(args.baseline/'transition_preflight.json')
    assert original and preflight and preflight['passed']
    assert original['steps_per_arm']==100000 and original['evaluation_interval']==20000
    assert all(digest(p)==h for p,h in original['sources'].items())
    write(root/'protocol.json',dict(**original,parallel_execution=True,
        baseline_root=str(args.baseline),preflight_source=str(args.baseline/'transition_preflight.json'),
        runner_sha256=digest(__file__)))
    train,development=records()
    files=[DEMOS/(r['case'].replace('/','__')+'.npz') for r in train]
    observations=[]
    for file in files:
        with np.load(file) as d:observations.append(d['observations'].copy())
    x=np.concatenate(observations)
    mean=x.mean(0);scale=np.maximum(x.std(0),.05)
    evaluation,initial=train_arm(root,train,development,files,mean,scale,11,
        'dynamic_teacher',100000,False,20000)
    expected=read(args.baseline/'seed_11/fixed_demo/initialization.json')['fingerprints']
    assert initial==expected
    assert all(digest(p)==h for p,h in original['sources'].items())
    write(root/'status.json',dict(phase='teacher_100k_finished',execution_completed=True,
        proposals=100000,completed=evaluation['completed'],paired_initialization_verified=True))
    from tools.gfr17_feedback_report import summarize
    summarize(root)


def paired(base,teach):
    a={r['case']:r for r in base['rows']};b={r['case']:r for r in teach['rows']}
    assert a.keys()==b.keys()
    rows=[dict(case=k,fixed_completed=a[k]['completed'],teacher_completed=b[k]['completed'],
        fixed_progress=a[k]['progress'],teacher_progress=b[k]['progress']) for k in sorted(a)]
    splits={}
    for split in ('train','development'):
        selected=[r for r in rows if r['case'].startswith(split+'_')]
        splits[split]=dict(cases=len(selected),fixed_completed=sum(r['fixed_completed'] for r in selected),
            teacher_completed=sum(r['teacher_completed'] for r in selected),
            fixed_mean_progress=sum(r['fixed_progress'] for r in selected)/len(selected),
            teacher_mean_progress=sum(r['teacher_progress'] for r in selected)/len(selected))
    return dict(proposals=base['proposals'],splits=splits,rows=rows,
        gained=[r['case'] for r in rows if r['teacher_completed'] and not r['fixed_completed']],
        lost=[r['case'] for r in rows if r['fixed_completed'] and not r['teacher_completed']],
        fixed_terminal_calibration=base['terminal_calibration'],
        teacher_terminal_calibration=teach['terminal_calibration'])


def supervise(args):
    root=args.root
    fixed=args.baseline/'seed_11/fixed_demo'
    teach=root/'teacher_run/seed_11/dynamic_teacher'
    handoff=False
    while True:
        fixed_result=read(fixed/'result.json')
        if fixed_result and fixed_result.get('execution_completed') and not handoff:
            # The original baseline is complete and serialized. Its next action
            # would be to redundantly train the teacher arm; stop only that unit.
            run=subprocess.run(['systemctl','--user','stop',BASE_SERVICE],capture_output=True,text=True)
            if run.returncode:
                raise RuntimeError('Cannot stop redundant serial runner: '+run.stderr)
            write(args.baseline/'parallel_handoff.json',dict(planned_stop=True,scientific_failure=False,
                fixed_demo_completed=True,proposals=fixed_result['proposals'],
                teacher_root=str(root/'teacher_run'),reason='User requested parallel arms; redundant serial teacher disabled'))
            write(args.baseline/'status.json',dict(phase='fixed_100k_complete_teacher_external',
                execution_completed=False,fixed_proposals=fixed_result['proposals'],
                parallel_status=str(root/'status.json'),planned_handoff=True))
            handoff=True
        aa=read(fixed/'evaluations.json') or []
        bb=read(teach/'evaluations.json') or []
        a={r['proposals']:r for r in aa};b={r['proposals']:r for r in bb}
        comparisons=[paired(a[n],b[n]) for n in sorted(a.keys()&b.keys())]
        write(root/'paired_evaluations.json',comparisons)
        ia=read(fixed/'initialization.json');ib=read(teach/'initialization.json')
        equal=None if not ia or not ib else ia==ib
        if equal is False:raise AssertionError('Paired initial Actor/Critics/optimizer state differs')
        fixed_status=read(fixed/'status.json')
        teacher_status=read(teach/'status.json') or read(root/'teacher_run/status.json')
        teacher_result=read(teach/'result.json')
        done=bool(fixed_result and teacher_result and fixed_result.get('execution_completed') and teacher_result.get('execution_completed'))
        status=dict(phase='parallel_finished' if done else 'parallel_training',execution_completed=done,
            fixed_demo=fixed_status,dynamic_teacher=teacher_status,
            matched_evaluations=[r['proposals'] for r in comparisons],
            paired_initialization_equal=equal,baseline_handoff=handoff,
            note='Parallel timings are not exclusive latency evidence; compare success at matched proposal budgets.')
        write(root/'status.json',status)
        if done:
            assert comparisons[-1]['proposals']==100000
            final=comparisons[-1]
            write(root/'gate.json',dict(execution_completed=True,passed=bool(final['gained']) and not final['lost'],
                seed=11,steps_per_arm=100000,heldout_evaluated=False,gained=final['gained'],lost=final['lost'],
                scope='single-seed development comparison, not held-out qualification'))
            return
        for folder,is_fixed in [(args.baseline,True),(root/'teacher_run',False)]:
            error=read(folder/'error.json')
            service=read(folder/'service_result.json')
            if error or (service and service.get('SERVICE_RESULT')!='success' and not (is_fixed and handoff)):
                write(root/'status.json',dict(**{**status,'phase':'arm_stopped_on_error'},error_root=str(folder),error=error,service=service))
                return
        time.sleep(2)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    p.add_argument('--baseline',type=Path,required=True)
    p.add_argument('--mode',choices=['teacher','supervise'],required=True)
    args=p.parse_args();args.root=args.root.resolve();args.baseline=args.baseline.resolve()
    args.root.mkdir(parents=True,exist_ok=True)
    try:
        (teacher if args.mode=='teacher' else supervise)(args)
    except Exception:
        where=args.root/'teacher_run' if args.mode=='teacher' else args.root
        where.mkdir(exist_ok=True)
        write(where/'error.json',dict(traceback=traceback.format_exc()))
        raise
