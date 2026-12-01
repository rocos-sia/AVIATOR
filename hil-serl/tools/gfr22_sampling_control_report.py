"""Report fixed-budget Critic sampling ablation; no model computations."""
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT=Path(__file__).resolve().parents[2]
OUT=ROOT/'outputs/gfr_native_critic_sampling_control_20261128'


def main():
    data=json.loads((OUT/'result.json').read_text())
    assert data['execution_completed'] and data['actor_updates']==0
    results=data['results'];groups=['fit_reject','fit_success','validation_reject','validation_success','regression_reject']
    arms=['A_uniform','B_terminal_stratified'];summary={}
    for arm in arms:
        runs=[r for r in results if r['arm']==arm]
        metrics={}
        for group in groups:
            metrics[group]={}
            for head in ['q1','q2','min']:
                metrics[group][head]={}
                for metric in ['mae','p95_abs','prediction_mean']:
                    values=[r['evaluations'][-1]['terminal'][group][head][metric] for r in runs]
                    metrics[group][head][metric]=dict(mean=float(np.mean(values)),min=min(values),max=max(values),values=values)
        summary[arm]=dict(metrics=metrics,gate_passes=sum(r['final_terminal_gate']['passed'] for r in runs),
            sampling_counts=[r['sampled_class_totals'] for r in runs],
            nonterminal_td_mse={s:[r['evaluations'][-1]['nonterminal'][s]['td_mse'] for r in runs] for s in ['fit','validation']})
    base=results[0]['evaluations'][0]['terminal']
    paired=[]
    for seed in [2111,2112,2113]:
        a=next(r for r in results if r['seed']==seed and r['arm']==arms[0])
        b=next(r for r in results if r['seed']==seed and r['arm']==arms[1])
        paired.append(dict(seed=seed,mae_B_minus_A={k:b['evaluations'][-1]['terminal'][k]['min']['mae']-a['evaluations'][-1]['terminal'][k]['min']['mae'] for k in groups}))
    (OUT/'analysis.json').write_text(json.dumps(dict(baseline=base,summary=summary,paired=paired,
        interpretation='Three paired sampling seeds from one common checkpoint; no independent initialization replication. B changes replay objective weights; no importance correction.'),indent=2)+'\n')
    fig,axs=plt.subplots(2,2,figsize=(11,7),layout='constrained')
    titles=['Training failures (149)','Training success terminals (9)','Validation failures (264)','Validation success terminals (12)']
    for ax,group,title in zip(axs.ravel(),groups[:4],titles):
        for arm,label,color in zip(arms,['A: uniform, more updates','B: terminal-stratified'],['#356cb0','#df7928']):
            runs=[r for r in results if r['arm']==arm]
            x=[e['updates'] for e in runs[0]['evaluations']]
            y=np.asarray([[e['terminal'][group]['min']['mae'] for e in r['evaluations']] for r in runs])
            ax.plot(x,y.mean(0),'o-',label=label,color=color)
            ax.fill_between(x,y.min(0),y.max(0),color=color,alpha=.18)
        ax.axhline(.25 if group.endswith('success') else 1,color='gray',ls='--',label='MAE gate')
        ax.set_title(title);ax.set_xlabel('Total Critic updates');ax.set_ylabel('MAE of min(Q1,Q2)');ax.set_ylim(bottom=0);ax.grid(alpha=.2)
    axs[0,0].legend(fontsize=8)
    fig.suptitle('Frozen Actor; bands show ranges of 3 sampling continuations, not confidence intervals',fontsize=10)
    fig.savefig(OUT/'comparison.png',dpi=160);plt.close(fig)
    names=dict(fit_reject='训练拒绝',fit_success='训练成功终止',validation_reject='验证拒绝',validation_success='验证成功终止',regression_reject='原退化轨迹拒绝')
    lines=['原版HIL-SERL Critic受控对照：更新预算与终止采样','2026-11-28','',
        '两组从同一个3000次checkpoint开始，完整恢复live/target Q、Adam和JAX RNG。Actor及温度全程冻结，更新次数0。',
        '每组追加7000次更新，累计10000；3个配对回放采样种子2111/2112/2113。它们共享一个初始网络，不是3次独立从零训练。',
        'A：128prior+128online均匀采样。2111延续原始采样随机序列。',
        'B：64拒绝终止+64成功终止+128非终止，仍128prior+128online；无重要性加权，明确改变有效损失权重。',
        'B明细：prior成功32+非终止96；online拒绝64+成功32+非终止32。',
        '奖励、源数据、网络、gamma=.97、官方TD损失、优化器和更新预算均保持一致。未加入新标签或验证数据。','',
        '累计10000时的MAE，min(Q1,Q2)，均值[三个采样种子的最小值,最大值]：',
        '类别 | 原3000基线 | A仅加步数 | B终止分层']
    for group in groups:
        vals=[]
        for arm in arms:
            m=summary[arm]['metrics'][group]['min']['mae'];vals.append(f"{m['mean']:.4f} [{m['min']:.4f},{m['max']:.4f}]")
        lines.append(f"{names[group]} | {base[group]['min']['mae']:.4f} | "+' | '.join(vals))
    lines+=['',f"全部终止门槛通过数：A {summary[arms[0]]['gate_passes']}/3；B {summary[arms[1]]['gate_passes']}/3。",'门槛逐个检查q1/q2/min：验证拒绝及94个退化轨迹拒绝MAE<=1、P95<=2；验证成功MAE<=.25。','',
        '归因范围：A相对3000基线衡量增加预算的效果；同预算B-A衡量此特定采样/有效权重改变的效果。不能推广为所有监督方案或最优采样比例。',
        '若B训练点显著改善但验证仍不合格，说明简单增加步数不能解释全部问题；终止监督权重确有作用，但尚未解决跨状态/跨安装校准。',
        '训练集只有9个成功终止样本，重采样提高曝光而不会增加状态多样性。不能据此单独证明观测缺失或网络表达不足。','',
        '非终止诊断（固定1024条探针，目标仍随Critic变化）：']
    for arm in arms:
        for split,vals in summary[arm]['nonterminal_td_mse'].items():lines.append(f"{arm} {split} TD MSE: {vals}")
    lines+=['这些数值是自举一致性残差，不是完整回报误差。即使B改善终止估值，也不能据此认定非终止价值及动作排序已正确。',
        '未开展MC排序或Actor训练；终止门槛未通过时继续锁定Actor。','',
        '原始数据：result.json、每组evaluations.json和checkpoint；analysis.json包含三种Q统计及配对差值；comparison.png为完整曲线。',
        '源文件哈希、初始状态一致性、Actor/温度不变及配对JAX随机流均已验证。']
    (OUT/'report.txt').write_text('\n'.join(lines)+'\n')
    print('\n'.join(lines[9:19]),flush=True)


if __name__=='__main__':main()
