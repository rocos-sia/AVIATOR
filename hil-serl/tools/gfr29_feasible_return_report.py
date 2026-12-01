"""Summarize paired finite-set action rankings and independent task completions."""
import json
from itertools import combinations
from pathlib import Path

import numpy as np

out = Path(__file__).resolve().parents[2] / 'outputs/gfr29_feasible_return_audit'
def read(name):
    return json.loads((out/name).read_text())

def main():
    assert read('status.json')['completed']
    rows = []
    lines = ['GFR29 冻结 Critic 的同状态可行动作回放', '',
             '每个状态从先前已通过的池中预选 4 个动作（一步裕量最大，其余按动作空间最远点依次选取）。',
             '每个初始动作配对 4 组后续随机数，走到原轨迹终点或首次拒绝。指标是给定快照的剩余轨迹结果。',
             '原 SAC 60k/120k 使用各自 Actor 的熵回报（gamma=.999）。原生 GFR28 三组共享同一冻结随机 Actor（gamma=.97，无熵备份）。',
             '正差表示相对一步裕量选择有收益。原生各组的三个 Critic 采样种子使用同一批回放。',
             '有限候选最佳按同一批回放估计，包含选优偏差。四次重复和三个开发状态只适合机制诊断。','']
    for path in sorted(out.glob('*_candidates.json')):
        state = path.name.removesuffix('_candidates.json')
        data = read(path.name)
        for policy in ('native','60000','120000'):
            runs = [[read(f'{state}_{policy}_{a}_{s}.json') for s in read('protocol.json')['seeds']] for a in range(4)]
            assert not any(r['censored'] for group in runs for r in group)
            ret = np.array([[r['target'] for r in group] for group in runs])
            comp = np.array([[int(r['completed']) for r in group] for group in runs])
            steps = np.array([[r['accepted'] for r in group] for group in runs])
            keys = [k for k in data['q'] if (k not in ('60000','120000') if policy=='native' else k==policy)]
            margin_scores = np.array([r['score'] for r in data['candidates']])
            tied = np.flatnonzero(np.isclose(margin_scores, margin_scores.max(), rtol=0, atol=1e-10))
            for key in keys:
                heads = np.array(data['q'][key])
                scores = heads.min(axis=1)
                idx = int(scores.argmax())
                dif = ret[idx]-ret[0]
                pairs = []
                for i,j in combinations(range(4),2):
                    d = ret[i]-ret[j]
                    se = d.std(ddof=1)/np.sqrt(len(d))
                    pairs.append(dict(i=i,j=j,return_diff=float(d.mean()),se=float(se),q_diff=float(scores[i]-scores[j]),
                                      separated=bool(abs(d.mean())>max(2*se,1e-4)),correct=bool((scores[i]-scores[j])*d.mean()>0)))
                rows.append(dict(state=state,key=key,chosen=idx,mean_return=ret.mean(1).tolist(),completion=comp.mean(1).tolist(),
                                 accepted_steps=steps.mean(1).tolist(),delta_return=float(dif.mean()),paired_se=float(dif.std(ddof=1)/2),
                                 delta_completion=float((comp[idx]-comp[0]).mean()),available_return=float(ret.mean(1).max()-ret[0].mean()),
                                 available_completion=float(comp.mean(1).max()-comp[0].mean()),pairs=pairs,
                                 margin_ties=tied.tolist(),delta_vs_uniform_ties=float(ret[idx].mean()-ret[tied].mean()),
                                 completion_delta_vs_uniform_ties=float(comp[idx].mean()-comp[tied].mean())))
            lines.append(f'{state} {policy}: 四个候选完成次数 {comp.sum(1).tolist()}/4, 平均接受步数 {steps.mean(1).tolist()}, 平均回报 {ret.mean(1).round(3).tolist()}')
    lines += ['', '逐 Critic 结果：选中候选编号（0为裕量规则），三个状态等权回报差、完成率差，有区分信号的动作对排序正确数/总数（差大于2个配对标准误，仅描述性）。']
    summary = {}
    for key in sorted({r['key'] for r in rows}):
        group = [r for r in rows if r['key']==key]
        pairs = [p for r in group for p in r['pairs'] if p['separated']]
        summary[key] = dict(choices=[r['chosen'] for r in group],delta_return=float(np.mean([r['delta_return'] for r in group])),
                            delta_completion=float(np.mean([r['delta_completion'] for r in group])),
                            correct=sum(p['correct'] for p in pairs),separated=len(pairs),
                            delta_vs_uniform_ties=float(np.mean([r['delta_vs_uniform_ties'] for r in group])),
                            chosen_completed=sum(round(4*r['completion'][r['chosen']]) for r in group),
                            margin_completed=sum(round(4*r['completion'][0]) for r in group),
                            oracle_completed=sum(round(4*max(r['completion'])) for r in group),
                            oracle_return_gain=float(np.mean([r['available_return'] for r in group])),
                            states_with_return_spread=sum(any(p['separated'] for p in r['pairs']) for r in group))
        lines.append(f'{key}: {summary[key]}')
    lines += ['', '完成与回报分别解读。以下为三个状态等权的高 Q 减一步裕量；分母 12 为每状态 4 组噪声。']
    for label in ['control','features_only','margin_only','60000','120000']:
        ss = [v for k,v in summary.items() if k == label or k.startswith(label+'_')]
        gains = [round(v['delta_return'],4) for v in ss]
        wins = [v['chosen_completed'] for v in ss]
        lines.append(f"{label}: 高 Q 完成 {wins}/12, 裕量完成 {ss[0]['margin_completed']}/12, "
                     f"四候选按完成次数事后选优 {ss[0]['oracle_completed']}/12, 高 Q 回报差 {gains}.")
    lines += ['', '检查过每个首动作通过、原观测恢复、每步修正计数为零及接受运动的独立几何审计。'
              '原 60k 与 120k 的后续随机策略各自匹配对应 Critic；该对照只改变一次首动作，无法确定造成训练退化的更新机制。'
              '数值是模拟器中从拒绝前状态起的剩余任务结果。高 Q 与一步裕量均使用离线候选选择。']
    focus = 'train_02__traj_0000'
    data = read(focus+'_candidates.json')
    probe = next(r for r in rows if r['state']==focus and r['key']=='60000')
    lines += ['', 'train_02 的 60k 接续：动作 / 一步裕量 / min-Q / 四次平均实际熵回报 / 完成次数']
    for i,cand in enumerate(data['candidates']):
        lines.append(f"{cand['action']} | {cand['score']:.6f} | {min(data['q']['60000'][i]):.4f} | "
                     f"{probe['mean_return'][i]:.4f} | {round(4*probe['completion'][i])}/4")
    (out/'analysis.json').write_text(json.dumps(dict(rows=rows,summary=summary),indent=2))
    (out/'report.txt').write_text('\n'.join(lines)+'\n')
if __name__=='__main__':
    main()
