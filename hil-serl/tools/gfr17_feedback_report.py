"""Read-only evidence aggregation for the scratch teacher-feedback experiment."""
import argparse
import json
from pathlib import Path


def read(path):
    return json.loads(path.read_text())


def summarize(root):
    groups = []
    for folder in sorted(root.glob('seed_*/*')):
        if not folder.is_dir() or not (folder/'evaluations.json').exists(): continue
        evaluations = []
        for evaluation in read(folder/'evaluations.json'):
            splits = {}
            for split in ('train','development'):
                rows = [r for r in evaluation['rows'] if r['case'].startswith(split+'_')]
                if rows:
                    splits[split] = dict(cases=len(rows),completed=sum(r['completed'] for r in rows),
                        mean_progress=sum(r['progress'] for r in rows)/len(rows),
                        completed_cases=[r['case'] for r in rows if r['completed']])
            evaluations.append(dict(proposals=evaluation['proposals'],splits=splits,
                                    terminal_calibration=evaluation['terminal_calibration']))
        windows = []
        log = folder/'learning.jsonl'
        if log.exists():
            previous = dict(proposals=0,interventions=0,proposal_rejections=0,teacher_no_action=0)
            for row in [json.loads(line) for line in log.read_text().splitlines()]:
                if row['proposals'] % 5000: continue
                n = row['proposals']-previous['proposals']
                windows.append(dict(end_proposal=row['proposals'],proposals=n,
                    intervention_rate=(row['interventions']-previous['interventions'])/n,
                    rejection_rate=(row['proposal_rejections']-previous['proposal_rejections'])/n,
                    teacher_unavailable=row['teacher_no_action']-previous['teacher_no_action']))
                previous = row
        exposure = {}
        last_count = read(folder/'result.json')['proposals'] if (folder/'result.json').exists() else 0
        worker = folder/'worker_0.jsonl'
        if worker.exists():
            resets = [json.loads(line) for line in worker.read_text().splitlines()
                      if '"event": "reset"' in line]
            for i,reset in enumerate(resets):
                end = resets[i+1]['proposal'] if i+1<len(resets) else last_count
                if end>=reset['proposal']:
                    exposure[reset['case']] = exposure.get(reset['case'],0)+end-reset['proposal']
        groups.append(dict(seed=folder.parent.name,arm=folder.name,evaluations=evaluations,
            windows=windows,case_proposal_exposure=exposure,
            result=read(folder/'result.json') if (folder/'result.json').exists() else None))
    report = dict(groups=groups,gate=read(root/'gate.json') if (root/'gate.json').exists() else None,
        caveats=[
            'Teacher-assisted training completions are never counted as independent policy successes.',
            'The dynamic-teacher arm includes teacher transitions and counterfactual rejection labels; the two contributions are not separately ablated.',
            'Equal proposal and optimizer-update budgets do not imply equal acquisition cost or equal visited-state distributions.',
            'A negative result at the declared budget does not prove failure at larger budgets; stopping rules are defined by each run protocol.',
            'Both arms are new HIL-SERL-style state-based adaptations. Their contrast does not isolate changes relative to the old60k SAC configuration.',
            'No original30 qualification states or held-out installations are evaluated.',
            'Inference timing during training is diagnostic, not exclusive target-controller latency evidence.'
        ])
    (root/'interpretation.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(dict(groups=len(groups),gate=report['gate'])))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    summarize(p.parse_args().root)
