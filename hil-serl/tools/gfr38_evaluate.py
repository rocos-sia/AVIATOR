"""Evaluate only the predetermined final Critic from each branch on the unchanged blind lock."""
from pathlib import Path
import numpy as np
import torch
from tools.gfr38_fit import OUT,BLIND,prev,fingerprint,read,dump,sha,NAMES

MODES=('original',*NAMES)
GROUPS=('small','large','near','all')

def label(x):
    if x>1e-6:return '对'
    if x< -1e-6:return '反'
    return '平'

def tags(r):
    return ['all',('large' if r['return_gap']>=1 else 'small')]+(['near'] if r['near'] else [])

def counts(rows):
    return {m:[sum(label(r['dq'][m][2])==v for r in rows) for v in ('对','反','平')] for m in MODES}

@torch.inference_mode()
def run():
    prev.require_memory_limit();torch.set_num_threads(1)
    proto=read(OUT/'protocol.json')
    assert sha(BLIND/'lock.json')==proto['blind_lock_sha'] and sha(BLIND/'predictions.json')==proto['baseline_predictions_sha']
    locked=read(BLIND/'lock.json')
    def key(r):return (r['seed'],r['case'],r['group'])
    ext={}
    for f,h in proto['verification'].items():
        path=BLIND/f
        assert sha(path)==h
        ext.update({key(r):r for r in read(path)['verified']})
    old={key(r):r for r in read(BLIND/'predictions.json')['rows']}
    rows=[]
    for seed in (11,23):
        fit=read(OUT/f'fit_{seed}.json')
        assert fit['protocol']==sha(OUT/'protocol.json') and fit['actor_updates']==0
        actor,qs,_=prev.networks(seed)
        assert fingerprint(actor)==fit['actor'] and fingerprint(qs)==fit['initial_critic']
        selected=[r for r in locked['selected'] if r['seed']==seed and r['group']!='short_only']
        assert len(selected)==8
        scores={key(r):dict() for r in selected}
        for m in MODES:
            if m!='original':
                path=OUT/f'critic_{seed}_{m}.pt'
                assert sha(path)==fit['outputs'][m]
                qs.load_state_dict(torch.load(path,map_location='cuda',weights_only=True))
            for r in selected:
                x=prev.tensor([r['feat']]*2);a=prev.tensor([b['action'] for b in r['actions']])
                v=torch.cat([q(x,a) for q in qs],dim=1)
                vals=torch.cat([v,v.amin(1,keepdim=True)],dim=1)
                diff=(vals[r['winner']]-vals[1-r['winner']]).cpu().numpy()
                if m=='original':
                    np.testing.assert_allclose(old[key(r)]['winner_minus_loser'],diff,rtol=0,atol=1e-5)
                scores[key(r)][m]=diff.tolist()
        for r in selected:
            ex=ext[key(r)];rows.append(dict(seed=seed,case=r['case'],group=r['group'],step=r['step'],
                near=r['actor_radius']<=.100002,return_gap=ex['return_gap'],dq=scores[key(r)],label_source=r['stage'],
                accepted=[int(b['accepted']) for b in ex['branches']],winner=r['winner']))
    rows.sort(key=lambda r:(r['seed'],r['case']))
    summary={}
    for seed in (11,23,'both'):
        selected=[r for r in rows if seed=='both' or r['seed']==seed]
        summary[str(seed)]={k:counts([r for r in selected if k in tags(r)]) for k in GROUPS}
    assert [summary['both'][k]['original'][0] for k in ('small','large','near')]==[3,7,5]
    dump(OUT/'evaluation.json',dict(rows=rows,summary=summary,lock_sha=proto['blind_lock_sha'],ties=1e-6))
    lines=['# 冻结 Actor 的 Critic 回报差监督对照','','种子 11 和 23 均从自己的 40k 双 Critic 和目标 Critic 出发。各臂使用从零初始化的相同 Adam、学习率 0.00003 和 512 次更新；无中途模型选择。奖励、折扣 0.999、Actor 及温度固定。每次更新用完全相同的 128 条示范、96 条原学生转移及 32 条新分支首步转移，另保留原终止监督。两臂的行号、顺序及冻结 Actor 的 SAC 目标动作和熵项逐批共用；目标 Critic 随本臂正常 Polyak 更新。TD 组只用原 SAC 价值与终止目标，TD+差值组额外令每个 Critic 的同状态动作 Q 差拟合实测 192 步折扣环境回报差，采用权重 1 的平滑 L1 损失。分支以确定性冻结 Actor 续跑，达到 192 步截断不补值。','',
    '## 锁定评测','','16 对持续分歧分支沿用上轮两种子共 14 个不同安装–轨迹案例。同一案例在每个种子最多一票。小回报差为 192 步实测差小于 1，大回报差为至少 1；Actor 附近要求两动作均距冻结 Actor 原动作至多 0.1（浮点容差）。后一个子集与前两组重叠。每格显示把较长存活动作排在前面的数量/总数，使用两 Critic 对各动作打分的较小值，平局容差为 0.000001。','','| 种子 | 子集 | 原 40k | 仅 TD 及终止监督 | TD 及终止监督 + 差值 |','|---|---|---:|---:|---:|']
    for seed in ('11','23','both'):
        for k in GROUPS:
            v=summary[seed][k];n=sum(v['original'])
            lines.append('| '+' | '.join([seed,dict(small='小差',large='大差',near='Actor 附近',all='全部')[k],
                          *[f'{v[m][0]}/{n}' for m in MODES]])+' |')
    lines+=['','## 每一对动作','','ΔQ 为实测较长寿命动作减较短寿命动作，正值方向正确。回报差由统一 192 步重放提供。','','| 种子 | 安装/轨迹 | 状态步 | 实测回报差 | Actor 附近 | 原 ΔQ | TD ΔQ | TD+差值 ΔQ |','|---:|---|---:|---:|---|---:|---:|---:|']
    for r in rows:
        lines.append('| '+' | '.join([str(r['seed']),r['case'],str(r['step']),f"{r['return_gap']:.4f}",'是' if r['near'] else '否',
                    *[f"{label(r['dq'][m][2])} {r['dq'][m][2]:+.6f}" for m in MODES]])+' |')
    lines+=['','## 训练数据覆盖','','从排除盲测指令后的训练归档选取 8 个安装、16 条轨迹、32 个安装–轨迹组合。两个种子各用自身冻结策略产生的分支，同一种子两臂共用全部数据。每对首步均通过直接执行及独立审计。按回报差绝对值分为小于 0.001、0.001 到小于 1、至少 1 三层；从有样本的层近似等额抽样。旧静态缓冲区另剔除同指令的 0094、0219 减速示范各 44 行。原始 40k 权重保留其已有训练历史。','',
    '| 种子 | 有动作对的案例数 | 新动作对数 | 三层对数 | 三层各自涉及案例数 |','|---:|---:|---:|---|---|']
    for seed in (11,23):
        v=read(OUT/f'fit_{seed}.json')['paired_data']
        lines.append('| '+' | '.join(map(str,[seed,v['n_cases'],v['pairs'],v['strata'],v['cases_per_stratum']]))+' |')
    (OUT/'report.md').write_text('\n'.join(lines)+'\n')
    dump(OUT/'complete.json',dict(evaluation=sha(OUT/'evaluation.json'),protocol=sha(OUT/'protocol.json'),
         fit={s:sha(OUT/f'fit_{s}.json') for s in (11,23)},actor_updates=0,
         critic_updates_per_seed_arm=512,code={p.name:sha(p) for p in Path(__file__).parent.glob('gfr38*.py')}))

if __name__=='__main__':run()
