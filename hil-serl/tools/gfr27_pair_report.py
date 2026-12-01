"""Fixed-endpoint local terminal pair balance results; no learning."""
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT=Path(__file__).resolve().parents[2]
OUT=ROOT/'outputs/gfr_critic_local_pair_balance_20261128'
ARMS=['control','balanced_distributed','balanced_same_batch']
LABELS=['Original S+R+N','Balanced / distributed','Balanced / same batch']
METRICS={
    'fit_success':('original','fit_success'),'fit_reject':('original','fit_reject'),
    'success_coverage':('extra','success_coverage'),'new_reject':('extra','new_reject'),
    'validation_success':('original','validation_success'),'validation_reject':('original','validation_reject'),
    'later_success_seen':('extra','later_success_seen'),'later_success_unseen':('extra','later_success_unseen'),
    'later_reject_seen':('extra','later_reject_seen'),'later_reject_unseen':('extra','later_reject_unseen'),
    'regression_reject':('original','regression_reject')}

def main():
    d=json.loads((OUT/'result.json').read_text());assert d['completed'] and d['actor_updates']==0
    sampling=json.loads((OUT/'sampling_audit.json').read_text());proto=json.loads((OUT/'protocol.json').read_text())
    runs=d['results'];final={(r['arm'],r['seed']):r['evaluations'][-1] for r in runs}
    summary={};effects={}
    for arm in ARMS:
        ee=[final[arm,s] for s in [2111,2112,2113]]
        summary[arm]=dict(local_gate_passes=sum(r['local_gate'] for r in ee),global_gate_passes=sum(r['terminal_gate']['passed'] for r in ee),pairs=[],metrics={})
        for i in range(2):
            pp=[r['pairs'][i] for r in ee]
            summary[arm]['pairs'].append(dict(case=pp[0]['case'],target_margin=pp[0]['target_margin'],
                heads={h:{k:float(np.mean([p['heads'][h][k] for p in pp])) for k in pp[0]['heads'][h]} for h in ['q1','q2','min']},
                positive_twin_gap=float(np.mean([p['positive_twin_gap'] for p in pp])),
                negative_twin_gap=float(np.mean([p['negative_twin_gap'] for p in pp])),
                seed_passes=[p['passed'] for p in pp],seed_heads=[p['heads'] for p in pp]))
        for name,(section,key) in METRICS.items():
            vals=[r[section][key] for r in ee]
            summary[arm]['metrics'][name]=dict(n=vals[0]['n'],heads={h:{k:float(np.mean([v[h][k] for v in vals])) for k in ['mae','p95_abs','prediction_mean','target_mean']} for h in ['q1','q2','min']},seed_min_mae=[v['min']['mae'] for v in vals])
        grads={}
        for step in [10000,12500,15000,20000]:
            vv=[next(e for e in r['evaluations'] if e['updates']==step) for r in runs if r['arm']==arm]
            grads[str(step)]={name:{layer:float(np.mean([v['gradients']['cosines'][name][layer] for v in vv])) for layer in vv[0]['gradients']['cosines'][name]} for name in vv[0]['gradients']['cosines']}
        summary[arm]['gradient_cosines']=grads
    for arm in ARMS[1:]:
        effects[arm]={}
        for name,(section,key) in METRICS.items():
            delta=[final[arm,s][section][key]['min']['mae']-final['control',s][section][key]['min']['mae'] for s in [2111,2112,2113]]
            effects[arm][name]=dict(mean_delta=float(np.mean(delta)),paired_deltas=delta,improved_seeds=sum(x<0 for x in delta),no_harm_seeds=sum(x<=.1 for x in delta))
        watched=['validation_success','validation_reject','later_success_seen','later_success_unseen','later_reject_seen','later_reject_unseen','regression_reject']
        summary[arm]['no_harm_all_seeds_all_groups']=all(effects[arm][k]['no_harm_seeds']==3 for k in watched)
    analysis=dict(summary=summary,paired_effects=effects,sampling=sampling,actor_updates=0,
        source_hashes_unchanged=d['source_hashes_unchanged'],heldout30_used=False,actor_training_unlocked=False)
    (OUT/'analysis.json').write_text(json.dumps(analysis,indent=2)+'\n')
    lines=['AVIATOR GFR27：同状态边界正负动作的局部采样配平对照',
        '2026-11-28；Actor/温度冻结；CUDA训练；不增加网络、不增加每组更新预算。',
        '', '结果判断',
        '六次训练全部完成。分散配平及同批配平各三个种子均未通过局部门槛，原全局资格门槛也均0/3。Actor不解冻。',
        '曝光确已逐对1:1，但分散配平主要抬高正负两侧的折中估值：正例更接近+1的同时，邻近负例离-10更远；Margin变化较小。同批成对带来较大Margin改善，仍远未达到约11分的真实跳变。',
        '两个Q头共同存在明显估值偏差；不能将失败主要归咎于min算子或头间分歧。正负损失隐藏层梯度仍强负相关；这描述局部拟合拉扯，不证明表达能力达到上限。',
        '各组平均全局误差多数小幅变化，但按预先固定的逐种子增加<=.1无退化诊断，两种配平均未通过。尤其同批配平的后续跨安装成功MAE均值1.785→1.919，三个种子都恶化。只看原12条验证成功的平均改善会漏掉此退化。',
        '因此本轮排除了“只把这两个边界对曝光配成1:1即可同时学准”的充分性。可以把显式边界特征和显式margin监督列为后续受控候选，但本次没有训练这些方法，也不认为它们已被证明必要或有效。',
        '', '实验定义',
        '只选两组严格同状态边界动作对：train_05/traj_0000 净空边界，train_01/traj_0000 关节上限。每对同proposal、同完整128维观测；沿原动作线段两侧有限步DirectOnly验收标签均终止，成功约+1.006、拒绝约-10，目标差约11.006，不含bootstrap。',
        '每个种子均从原B10000恢复Adam/目标网络/RNG，再更新10000次，固定最终20000比较。三个配对采样种子，非三个独立网络初始化。control只读复用GFR26 S_R_N相同预算checkpoint。',
        'distributed：250更新块内每对实际曝光严格1:1，成功槽位在块内打乱。same_batch：相同成功样本多重集合，但每次目标负例出现时同批放入对应正例。固定64成功、64拒绝、128非终止；拒绝与非终止索引完全不变。没有增加pairwise/margin损失。',
        '配平会替换其他覆盖池成功动作的部分曝光，且distributed打乱块内成功样本顺序。因此与control的差异是局部成功采样调整，不能声称所有其他样本时序完全相同。两配平组各成功样本总次数完全相同。',
        '数据全部来自既有训练划分；未采集验证标签进入训练；原30留出状态不动。原源码/输入checkpoint/数据哈希保持不变，Actor与温度参数含target均核验冻结。',
        '', '实际曝光次数（正/负）']
    for r in sampling:
        lines.append(f"seed {r['seed']}: "+'; '.join(f"{p['case']}: 原{p['base_positive_draws']}/{p['negative_draws']}，配平{p['balanced_positive_draws']}/{p['negative_draws']}" for p in r['pairs']))
    lines += ['', '最终边界预测（三种子均值；target +1.006/-10.000, margin约11.006）']
    for arm in ARMS:
        lines.append(arm)
        for p in summary[arm]['pairs']:
            lines.append('  '+p['case'])
            for h,v in p['heads'].items():lines.append(f"    {h}: positive={v['positive']:.4f}, negative={v['negative']:.4f}, margin={v['margin']:.4f}; abs_error={v['positive_abs_error']:.4f}/{v['negative_abs_error']:.4f}, margin_error={v['margin_abs_error']:.4f}")
            lines.append(f"    twin_abs_gap positive={p['positive_twin_gap']:.4f}, negative={p['negative_twin_gap']:.4f}; per-seed gate={p['seed_passes']}")
    lines += ['', '全局与留出探针 min-Q MAE（三种子均值，低为好）','metric | '+' | '.join(ARMS)]
    for name in METRICS:lines.append(name+' | '+' | '.join(f"{summary[a]['metrics'][name]['heads']['min']['mae']:.4f}" for a in ARMS))
    for a in ARMS:
        lines.append(f"{a}: local_gate={summary[a]['local_gate_passes']}/3; global_gate={summary[a]['global_gate_passes']}/3")
        if a!='control':lines.append(f"  no_harm_all_seeds_all_watched_groups={summary[a]['no_harm_all_seeds_all_groups']}")
    lines += ['', '相对原对照的配对变化（负数为MAE改善）']
    for a,by in effects.items():
        lines.append(a)
        for name,v in by.items():lines.append(f"  {name}: delta={v['mean_delta']:+.5f}; paired={v['paired_deltas']}; improve={v['improved_seeds']}/3; increase<=.1={v['no_harm_seeds']}/3")
    lines += ['', '冻结梯度余弦（精确终止MSE；隐藏层三种子均值）']
    for a in ARMS:
        lines.append(a)
        for step,by in summary[a]['gradient_cosines'].items():
            lines.append('  '+step+': '+', '.join(k+'='+f"{v['hidden']:.6f}" for k,v in by.items()))
    lines += ['', '门槛及后续分流边界',
        '局部门槛预先固定：两个动作对逐对、逐头及min同时满足成功绝对误差<=.25、拒绝<=1、Margin误差<=1。原全局成功/拒绝/退化轨迹门槛保持不变。额外以相对control各组MAE增加<=.1作开发无退化诊断，三个种子分别检查，不是实机保证。',
        '若局部及全局同步改善，支持局部采样权重是可修复瓶颈；若只移动Q均值而Margin没有明显接近11，说明仍未学准边界跳变。双头一致只能排除严重头间分歧，不能证明正确。',
        '相邻正负标签的损失梯度相反，本身符合当前预测落在两目标之间的情形。余弦接近-1不能单独证明网络表达能力不足，也不是完整Adam训练的因果归因。',
        '若配平未通过：本轮仅排除这套固定预算局部配平作为充分修复；不能宣称(s,a)信息理论上不足或当前MLP达到表达上限。还可能有邻近样本权重、光滑函数优化、共享参数干扰和状态覆盖因素。显式边界特征/额外margin损失应作为后续受控候选，非已证必需方案。',
        '没有训练Actor或解锁Actor。只研究两个开发训练状态，12条原验证成功和12条后续成功，样本少；不构成策略成功率或跨安装可靠性结论。']
    (OUT/'report.txt').write_text('\n'.join(lines)+'\n')
    colors=['#777777','#377eb8','#e08036']
    fig,axs=plt.subplots(2,3,figsize=(15,8),layout='constrained')
    for i,title in enumerate(['Clearance boundary','Joint-limit boundary']):
        ax=axs[0,i]
        for j,(a,col,label) in enumerate(zip(ARMS,colors,LABELS)):
            p=summary[a]['pairs'][i]['heads']['min']
            ax.bar(np.array([0,1])+(j-1)*.24,[p['positive'],p['negative']],width=.24,color=col,label=label)
        ax.axhline(1.006,color='green',ls=':',lw=1);ax.axhline(-10,color='red',ls=':',lw=1)
        ax.set(xticks=[0,1],xticklabels=['Success','Reject'],ylabel='Mean min Q',title=title)
    axs[0,0].legend(fontsize=7)
    ax=axs[0,2]
    for j,(a,col,label) in enumerate(zip(ARMS,colors,LABELS)):
        ax.bar(np.arange(2)+(j-1)*.24,[p['heads']['min']['margin'] for p in summary[a]['pairs']],width=.24,color=col,label=label)
    ax.axhline(11.006,color='green',ls=':');ax.set(xticks=[0,1],xticklabels=['Clearance','Joint limit'],ylabel='Success Q - Reject Q',title='Exact terminal margin')
    for ax,name,title in zip(axs[1],['validation_success','validation_reject','later_reject_seen'],['Validation success (12)','Validation reject (264)','Later seen-install reject (582)']):
        section,key=METRICS[name]
        for a,col,label in zip(ARMS,colors,LABELS):
            vals=np.array([[e[section][key]['min']['mae'] for e in r['evaluations']] for r in runs if r['arm']==a]);x=np.array([10,12.5,15,20])
            ax.plot(x,vals.mean(0),'o-',color=col,label=label,ms=3)
            ax.fill_between(x,vals.min(0),vals.max(0),color=col,alpha=.1)
        ax.set(xlabel='Total Critic updates (k)',ylabel='min-Q MAE',title=title)
    fig.suptitle('GFR27 | Exact-state local pair balance | Frozen Actor | 3 paired sampling seeds; shade = range')
    fig.savefig(OUT/'comparison.png',dpi=160);plt.close(fig)
    print(json.dumps({a:dict(pairs=[p['heads']['min'] for p in summary[a]['pairs']],local=summary[a]['local_gate_passes'],global_gate=summary[a]['global_gate_passes'],metrics={k:v['heads']['min']['mae'] for k,v in summary[a]['metrics'].items()}) for a in ARMS},indent=2))

if __name__=='__main__':main()
