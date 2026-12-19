"""Summarize paired per-state effects and decisively separated within-state returns."""
from itertools import combinations
from pathlib import Path
import json
import hashlib
import numpy as np

OUT=Path('outputs/gfr36_train_transfer_20261201')
MODES=('raw','r2','physical','source_fixed','effect')
def read(p):return json.loads(p.read_text())
def med(x):return float(np.median(x)) if x else None
def fmt(x):return '—' if x is None else f'{x:+.4f}'
def fingerprint(path):return hashlib.sha256(path.read_bytes()).hexdigest()

def main():
    summary={'frames':[],'returns':[],'by_state':[]}
    lines=['# 训练安装之间的动作表示与短期分支回报','','## 动作表示','','使用种子 11、23 的 40k Actor，各建五个临时副本。只在训练安装 01 轨迹 0018 的事件上做一次监督梯度更新。标签为从原动作沿本地右 2 增余量方向移动 0.05 后的动作。原动作及标签均通过实际单步审计并确认余量增加才参加拟合。源、接收案例均来自训练安装；源端只更新一次，接收案例无更新。每组使用完全相同的原动作、教师式物理标签、网络、损失与学习率。每个种子的共同学习率仅由源端原坐标组确定，使源端平均动作变化为 0.025。两个原检查点的指纹逐项核验，Critic 更新为零。','','比较的是动作增量的坐标。原坐标直接输出原两维增量；右 2 坐标把第一维转向增大右 2 上限余量的方向；双物理量坐标用右 2 和预计最近壁面端点净空的两个单位导数做正交拟合，若退化则回到右 2 坐标。固定变换对照始终使用安装 01 第一帧的双物理量坐标。这四者的解码均保长。第五组还保留右 2 和净空变化的幅度，以源端两种灵敏度的中位数归一化，并用阻尼逆将物理增量解码成动作。每个奇异值 s 的逆系数为 1.04s/(s²+0.2²)，限制低灵敏度处的放大。另按相同 0.05 幅度重验动作方向。在安装 00、01、03 各取此前事件的五个状态，其他训练安装按固定轨迹顺序取首个符合条件且轨迹编号不同的五帧接近片段（余量 0–20 mrad，逐步降低）。同一事件内各帧相关。','','每格给出在原动作可行的共同状态上，更新后通过并增加右 2 余量超过 0.000001 mrad 的数量，以及实际余量变化中位数（mrad）。新增拒绝和实际净空变化存于汇总 JSON；余量中位数包含新拒绝候选的预测终点，正确数要求实际验收通过。','','| 种子 | 训练案例 | 原动作可行/总数 | 原坐标 | 右 2 坐标 | 右 2 与净空坐标 | 固定源端坐标 | 含灵敏度幅值 |','|---:|---|---:|---:|---:|---:|---:|---:|']
    for seed in (11,23):
        d=read(OUT/f'frames_{seed}.json')
        for case,rows in d['cases'].items():
            ok=[r for r in rows if r['base']['ok']]
            res={}
            for m in MODES:
                res[m]={}
                for key in ('actual','matched'):
                    a=[r['results'][m][key] for r in ok]
                    res[m][key]=dict(good=sum(t['passed'] and t['dr2']>1e-6 for t in a),
                         useful=sum(t['passed'] and t['dr2']>.01 for t in a),reject=sum(not t['passed'] for t in a),
                         recovered=sum(not r['base']['ok'] and r['results'][m][key]['passed'] for r in rows),
                         dr2=med([t['dr2'] for t in a]),dwall=med([t['dwall'] for t in a]),
                         worst_wall_change=min((t['dwall'] for t in a),default=None),
                         wall_losses=sum(t['dwall']<-1e-6 for t in a),move=med([t['move'] for t in a]))
            summary['frames'].append(dict(seed=seed,case=case,source=case==d['source'],base=len(ok),
                     n=len(rows),fallback=sum(r['fallback'] for r in rows),res=res))
            lines.append('| '+' | '.join([str(seed),case,'{}/{}'.format(len(ok),len(rows))]+
                 [str(res[m]['actual']['good'])+'，'+fmt(res[m]['actual']['dr2']) for m in MODES])+' |')
    lines+=['','## 相同初态的短回报','','每个事件五个相同初态，首步尝试原动作、半径 0.1 的八个邻近方向及九个固定网格动作。首步通过后由同一冻结 Actor 确定性接管，一步一次直接验收，拒绝即终止。使用 SAC 训练的奖励尺度和折扣 0.999，按 8、32、64 步计算真实累计环境回报，截断不补值。下表仅统计首步都通过的同状态动作。可区分状态要求最大与最小回报至少相差 1，相当于拒绝惩罚幅度的十分之一。Q 排序一致仅在回报差至少 1 的动作对上计算；相同 Q 计平局。短期确定性环境回报与 SAC 含熵长期目标不同。','','| 种子 | 训练案例 | 候选范围 | 首步通过/尝试 | 8/32/64 步可区分状态数 | 64 步 Q 排序同向/可区分对 |','|---:|---|---|---:|---:|---:|']
    for seed in (11,23):
        for install in ('train_00','train_03'):
            d=read(OUT/f'returns_{seed}_{install}.json')
            for family in ('local','all'):
                rows=[r for r in d['rows'] if family=='all' or r['family']=='local']
                agg={}
                for h in ('8','32','64'):
                    item=dict(informative=0,eligible=0,pairs=0,concordant=0,ties=0,failure_vs_cap=0,range=[])
                    for state in range(5):
                        vals=[r for r in rows if r['state']==state and r['first_ok']]
                        if len(vals)<2:continue
                        item['eligible']+=1
                        returns=[v['horizons'][h]['ret'] for v in vals]
                        spread=max(returns)-min(returns)
                        item['range'].append(spread)
                        item['informative']+=int(spread>=1)
                        pairs=agree=ties=0
                        for a,b in combinations(vals,2):
                            x,y=a['horizons'][h],b['horizons'][h]
                            delta=x['ret']-y['ret']
                            if abs(delta)<1:continue
                            pairs+=1;agree+=int((a['q']-b['q'])*delta>0)
                            ties+=int(a['q']==b['q'])
                            item['failure_vs_cap']+=int({x['stop'],y['stop']}=={'direct_rejected','cap'})
                        item['pairs']+=pairs;item['concordant']+=agree;item['ties']+=ties
                        summary['by_state'].append(dict(seed=seed,case=d['case'],family=family,h=int(h),
                                 state=state,actions=len(vals),gap=spread,pairs=pairs,agree=agree))
                    agg[h]=item
                n=sum(r['first_ok'] for r in rows)
                summary['returns'].append(dict(seed=seed,case=d['case'],family=family,n=n,
                        attempted=len(rows),horizons=agg))
                lines.append('| '+' | '.join([str(seed),d['case'],family,f'{n}/{len(rows)}',
                     '/'.join(str(v['informative']) for v in agg.values()),
                     f"{agg['64']['concordant']}/{agg['64']['pairs']}"])+' |')
    lines+=['','## 跨安装汇总','','排除源端。分母只含原动作通过的接收状态，两个种子分别统计。以下为共同学习率的实际单步更新，括号内为把每个接收动作的变化归一到 0.05 后的余量中位数。','','| 种子 | 表示 | 通过且余量增加/原动作可行 | 余量变化中位数 mrad（等幅） | 新拒绝 |','|---:|---|---:|---:|---:|']
    summary['pooled']=[]
    for seed in (11,23):
        d=read(OUT/f'frames_{seed}.json')
        rows=[r for c,v in d['cases'].items() if c!=d['source'] for r in v]
        valid=[r for r in rows if r['base']['ok']]
        for m in MODES:
            a=[r['results'][m]['actual'] for r in valid]
            b=[r['results'][m]['matched'] for r in valid]
            g=sum(t['passed'] and t['dr2']>1e-6 for t in a)
            reject=sum(not t['passed'] for t in a)
            x=med([t['dr2'] for t in a]);y=med([t['dr2'] for t in b])
            summary['pooled'].append(dict(seed=seed,mode=m,n=len(valid),total=len(rows),correct=g,
                       matched_correct=sum(t['passed'] and t['dr2']>1e-6 for t in b),rej=reject,median=x,matched=y))
            lines.append(f'| {seed} | {m} | {g}/{len(valid)} | {x:+.5f}（{y:+.5f}） | {reject} |')
    census=read(OUT/'chart_census.json')
    cases=census['cases']
    gap=max(r['decoder_minus_fixed'] for seed in (11,23) for rows in read(OUT/f'frames_{seed}.json')['cases'].values() for r in rows)
    lines+=['',f"独立扫描另外六个训练安装的 {len(cases)} 个案例，在 {sum(t['windows'] for t in cases)} 个符合条件的接近窗口末端，右 2 正余量导数与源方向的最小余弦为 {min(t['min_cos'] for t in cases):.9f}。窗口重叠，不能视为独立事件。本轮验收状态的双物理量正交解码矩阵与源端固定矩阵的最大差（Frobenius 范数）为 {gap:.8f}。",'','收益边界由两个训练种子、单个源事件、一次源端拟合和有限接收状态决定。训练外完整轨迹、端到端耗时以及正式 SAC 更新未在本轮评测。']
    (OUT/'summary.json').write_text(json.dumps(summary,indent=2))
    (OUT/'report.md').write_text('\n'.join(lines)+'\n')
    files=sorted(OUT.glob('frames_*.json'))+sorted(OUT.glob('returns_*.json'))
    assert len(files)==6
    manifest=dict(sources={str(p):fingerprint(p) for p in Path(__file__).parent.glob('gfr36_*.py')},
                  results={str(p):fingerprint(p) for p in files})
    (OUT/'manifest.json').write_text(json.dumps(manifest,indent=2))

if __name__=='__main__':
    main()
