"""Aggregate locked decisions at case and installation level after independent direct replay."""
from collections import Counter
import json
import numpy as np
from tools.gfr37_blind_score import OUT,read,dump,sha,counts,report,SEEDS

def main():
    pred=read(OUT/'predictions.json'); rows=pred['rows'];lock=read(OUT/'lock.json')
    files=list(OUT.glob('extended_*.json'));assert len(files)==8
    replay={}
    for f in files:
        d=read(f);assert d['lock_sha']==pred['lock_sha']
        for r in d['verified']:
            replay[r['seed'],r['case'],r['group']]=r
    assert len(replay)==len(rows)
    strong=[r for r in rows if r['group']!='short_only']
    summary=dict(replayed=len(rows),case_count=len({r['case'] for r in strong}),installs=sorted({r['case'].split('/')[0] for r in strong}),
                 by_seed={},by_install={},fixed=lock['fixed'])
    lines=['','## 将入选动作分别重放到 192 步','','每对从其原始状态重放，先核对原观察期限处的通过步数、终止原因和折扣回报，再把仍在运行的分支延至 192 步。下表的“≥1”要求在统一的 192 步环境回报口径下，长存活动作比另一动作至少多获得 1；该差值相当于一次拒绝惩罚的十分之一。','',
           '| 种子 | 持续分歧案例 | 不同安装 | 较长分支到 192 步仍可行或已完成 | 回报差 ≥1 的 min Q 正确/排反/平 | 两个动作距 Actor 均 ≤0.1 的 min Q 正确/排反/平 |','|---:|---:|---:|---:|---:|---:|']
    for seed in SEEDS:
        rr=[r for r in strong if r['seed']==seed]
        near=[r for r in rr if r['actor_radius']<=.100002]
        meaningful=[r for r in rr if replay[seed,r['case'],r['group']]['return_gap']>=1]
        survived=[r for r in rr if replay[seed,r['case'],r['group']]['kept_to_192']]
        installs=sorted({r['case'].split('/')[0] for r in rr})
        stat=dict(n=len(rr),installs=installs,correct_reversed_ties=counts(rr),primary=counts([r for r in rr if r['group']=='primary']),
                  near=counts(near),extended_contrast=counts(meaningful),survived=len(survived),
                  median_dq=float(np.median([r['winner_minus_loser'][2] for r in rr])) if rr else None)
        summary['by_seed'][seed]=stat
        for install in installs:
            group=[r for r in rr if r['case'].startswith(install+'/')]
            summary['by_install'][f'{seed}_{install}']=counts(group)
        lines.append('| '+' | '.join(map(str,[seed,len(rr),len(installs),len(survived),'/'.join(map(str,counts(meaningful))),
                                             '/'.join(map(str,counts(near)))]))+' |')
    lines+=['','每个种子内每个安装–轨迹组合最多记一例持续分歧；不同种子的相同案例在独立案例总数中去重。锁定的 32 个案例使用 32 条不同轨迹。采样优先照顾历史上接近拒绝的案例，细分组还使用过分支结局定位边界。这些比例适合检查冻结 Critic 在所选案例上的区分能力。']
    dump(OUT/'summary.json',summary)
    report()
    with (OUT/'report.md').open('a') as f:f.write('\n'.join(lines)+'\n')
    dump(OUT/'complete.json',dict(lock_sha=sha(OUT/'lock.json'),predictions_sha=sha(OUT/'predictions.json'),summary_sha=sha(OUT/'summary.json'),
             verification_files={p.name:sha(p) for p in files},code={p.name:sha(p) for p in __import__('pathlib').Path(__file__).parent.glob('gfr37*.py')},actor_updates=0,critic_updates=0))

if __name__=='__main__':main()
