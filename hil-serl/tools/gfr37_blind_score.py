"""Seal physics outcomes, then score the sealed actions with the frozen twin critics."""
import argparse
import json
from collections import Counter
from pathlib import Path
import numpy as np
import torch
from tools import gfr29_actor_critic_gradients as prev
from tools.gfr37_blind_branches import OUT, read, dump, sha, SEEDS, HORIZONS, fingerprint, qualified

def transient(p):
    base=p['branches'][0]
    eligible=[]
    for i,b in enumerate(p['branches'][1:],1):
        if min(base['accepted'],b['accepted'])<1: continue
        win,lose=(base,b) if base['accepted']>=b['accepted'] else (b,base)
        if lose['stop']!='direct_rejected' or win['accepted']<lose['steps']:continue
        eligible.append((win['accepted']-lose['accepted'],-i,dict(index=i,winner='base' if win is base else 'alternative',
                     failure_step=lose['steps'],gap=win['accepted']-lose['accepted'])))
    return max(eligible)[2] if eligible else None


def seal():
    assert not (OUT/'predictions.json').exists()
    protocol=read(OUT/'protocol.json')
    refs={};selected=[];fixed=[]
    for rec in protocol['cases']:
        for seed in SEEDS:
            stem=f"{seed}_{rec['case'].replace('/','__')}"
            orig=OUT/(stem+'.json');sup=OUT/('refined_'+stem+'.json')
            d=read(orig);s=read(sup)
            assert d['case']==s['case']==rec['case'] and d['seed']==s['seed']==seed
            refs[str(orig)]=sha(orig);refs[str(sup)]=sha(sup)
            primary=d['probes'][0]
            assert primary['stage']=='fixed' and primary['cap']==max(HORIZONS)
            base=primary['branches'][0]
            entry=dict(case=rec['case'],seed=seed,eligible=base['accepted']>=1 and
                       any(b['accepted']>=1 for b in primary['branches'][1:]),times={})
            for name,min_gap in [('any',1),('durable',8)]:
                times=[]
                for b in primary['branches'][1:]:
                    if min(b['accepted'],base['accepted'])<1:continue
                    win,lose=(base,b) if base['accepted']>=b['accepted'] else (b,base)
                    if lose['stop']=='direct_rejected' and win['accepted']>=lose['steps'] and (
                            win['accepted']-lose['accepted']>=min_gap or win['stop']=='end'):
                        times.append(lose['steps'])
                entry['times'][name]=min(times,default=None)
            fixed.append(entry)
            strong=next((p for p in d['probes'] if p['selected']),None)
            def add(group,p,tag):
                idx=tag['index']
                actions=[p['branches'][i] for i in (0,idx)]
                margin=np.linalg.norm(np.array(actions[0]['action'])-actions[1]['action'])
                assert .000001<margin<=.100002 and min(a['accepted'] for a in actions)>=1
                selected.append(dict(case=rec['case'],seed=seed,group=group,stage=p['stage'],step=p['step'],
                     pair_distance=margin,actor_radius=p.get('actor_radius',margin),feat=p['feat'],state=p['state'],
                     actions=actions,winner=0 if tag['winner']=='base' else 1,gap=tag['gap'],
                     failure_step=tag['failure_step'],cap=p['cap']))
            if strong:
                add('primary',strong,strong['selected'])
            elif s.get('pair'):
                p=s['pair'];add('refined',p,p['selected'])
            if strong is None:
                near=next((p for p in d['probes'] if transient(p)),None)
                if near:add('short_only',near,transient(near))
    dump(OUT/'lock.json',dict(protocol=sha(OUT/'protocol.json'),supplement=sha(OUT/'supplement.json'),
                             artifacts=refs,selected=selected,fixed=fixed))
    print('sealed',sha(OUT/'lock.json'),len(selected))


@torch.inference_mode()
def score():
    prev.require_memory_limit();torch.set_num_threads(1)
    lock=read(OUT/'lock.json');h=sha(OUT/'lock.json')
    assert all(sha(p)==v for p,v in lock['artifacts'].items())
    results=[];weights={}
    for seed in SEEDS:
        actor,critics,_=prev.networks(seed)
        before=[fingerprint(actor),fingerprint(critics)]
        for s in lock['selected']:
            if s['seed']!=seed:continue
            x=prev.tensor([s['feat']]*2);a=prev.tensor([t['action'] for t in s['actions']])
            qs=torch.cat([c(x,a) for c in critics],1).cpu().numpy()
            qs=np.column_stack((qs,qs.min(1)))
            winner=s['winner'];dq=qs[winner]-qs[1-winner]
            row={k:v for k,v in s.items() if k not in ('feat','state')}
            row.update(q=qs.tolist(),winner_minus_loser=dq.tolist())
            results.append(row)
        assert before==[fingerprint(actor),fingerprint(critics)];weights[seed]=before
    assert h==sha(OUT/'lock.json')
    dump(OUT/'predictions.json',dict(lock_sha=h,rows=results,weights=weights,device=torch.cuda.get_device_name(),
                    actor_updates=0,critic_updates=0))

def counts(rows,col=2):
    a=np.array([r['winner_minus_loser'][col] for r in rows])
    return [int((a>1e-6).sum()),int((a < -1e-6).sum()),int((abs(a)<=1e-6).sum())]

def report():
    lock=read(OUT/'lock.json');pred=read(OUT/'predictions.json');rows=pred['rows'];fixed=lock['fixed']
    assert pred['lock_sha']==sha(OUT/'lock.json')
    lines=['# 冻结 Critic 的邻近动作分支盲测','','每个安装四个案例，八个训练安装共 32 条不同轨迹指令。排除上轮评估的轨迹和开发、留出指令及模型。按另一批归档控制策略的结局分层选取，本批不是随机部署分布。每个种子使用自己的 40k Actor 确定性续跑，每步直接验收且独立审计，拒绝终止。首个动作对必须均通过，动作的欧氏距离至多 0.1（浮点容差）。对照冻结权重不更新。','','固定起点在读取本轮续跑结果前指定；从原动作向两个坐标的正负方向作小扰动。最多 192 步。下面按首次出现拒绝的位置分箱；持续分歧要求另一分支比失败分支多通过至少 8 步（含首次拒绝所在周期），或已完成任务。最晚端受 192 步限制。分箱按一个案例最早满足的动作对记，不使用主动追溯或细分样本来估计出现时间。','','| 种子 | 类型 | 有首步可行对/全部 | 2–8 | 9–32 | 33–64 | 65–128 | 129–192 |','|---:|---|---:|---:|---:|---:|---:|---:|']
    for seed in SEEDS:
        ff=[f for f in fixed if f['seed']==seed]
        for name in ('any','durable'):
            times=[v['times'][name] for v in ff if v['times'][name] is not None]
            hist=np.histogram(times,bins=[1,8.5,32.5,64.5,128.5,192.5])[0]
            lines.append('| '+' | '.join(map(str,[seed,name,f"{sum(f['eligible'] for f in ff)}/{len(ff)}",*hist]))+' |')
    lines+=['','## 按独立案例等权的盲测','','primary 为 Actor 原动作对邻近动作，先固定起点，再依次查参考分支拒绝前和归档末段。refined 仅用于尚无持续分歧的案例，通过实际结果细分首步动作区间，两个动作彼此邻近，但可能离 Actor 均值更远。short_only 只多通过 1–7 步，是补充观察，可能与 refined 的案例重合。主组与细分组在同一种子内不重叠。三列排序使用 Q1、Q2、逐动作的两者最小值。每列依次为正确/排反/平局，平局容差 1e-6。','','| 种子 | 分组 | 案例数 | Q1 | Q2 | min Q |','|---:|---|---:|---|---|---|']
    for seed in SEEDS:
        for group in ('primary','refined','primary+refined','short_only'):
            rr=[r for r in rows if r['seed']==seed and r['group'] in group.split('+')]
            cells=['/'.join(map(str,counts(rr,i))) for i in range(3)]
            lines.append('| '+' | '.join(map(str,[seed,group,len(rr),*cells]))+' |')
    lines+=['','## 逐案例','','正的 ΔQ 表示较长存活分支得分更高，步数差为实际观察下界（若幸存分支跑到上限）。','',
            '| 种子 | 案例 | 分组/来源 | 原轨迹步 | 首拒步 | 多通过步数 | 两动作距离 | 距 Actor 最远 | Δmin Q |','|---:|---|---|---:|---:|---:|---:|---:|---:|']
    for r in sorted(rows,key=lambda r:(r['seed'],r['case'],r['group'])):
        lines.append('| '+' | '.join(map(str,[r['seed'],r['case'],r['group']+'/'+r['stage'],r['step'],r['failure_step'],
                         r['gap'],f"{r['pair_distance']:.4f}",f"{r['actor_radius']:.4f}",f"{r['winner_minus_loser'][2]:+.6f}"]))+' |')
    lines+=['','盲测锁包含所有入选案例、原状态、两条动作、结局、输入特征、仿真结果文件摘要。该锁在载入 Critic 之前落盘，评分时重新核对。生存时间排序是可靠性指标，与 SAC 含熵长期回报目标有区别；多存活一步和整轨迹完成也应分别解读。']
    (OUT/'report.md').write_text('\n'.join(lines)+'\n')

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('task',choices=['seal','score','report'])
    args=p.parse_args();{'seal':seal,'score':score,'report':report}[args.task]()
