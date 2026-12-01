"""Summarize state-paired outcomes, keeping calibration and ranking distinct."""
from pathlib import Path
from statistics import mean
import json

out=Path(__file__).resolve().parents[2]/'outputs/gfr31_critic_return_probe'

def main():
    result=json.loads((out/'results.json').read_text())
    original=result['arms']['original'];focus=json.loads((out/'focal.json').read_text())
    lines=['60k Critic 的当步可行动作排序复核','',
           'train_02 原快照，60k Actor 与 Critic，使用与上一轮相同的六个新噪声；每个噪声对四动作共用。',
           '动作 | min-Q | 折扣软回报均值 | 接受步数 | 走完剩余轨迹次数']
    for g in focus:
        r=g['runs']
        lines.append(f"{g['action']} | {min(g['q']):.4f} | {mean(x['soft_return'] for x in r):.4f} | "
                     f"{[x['accepted'] for x in r]} | {sum(x['completed'] for x in r)}/6")
    lines+=['','其他轨迹：同一训练用参考指令用于拟合，两条整安装执行轨迹；另一参考指令和另外两个安装用于评估修复。'
            '轨迹均来自原训练安装库，此划分针对本次 Critic 修复。每状态四个直接可行动作、四组配对噪声、拒绝或原轨迹终点终止。',
            '亏损 = 相同四动作中实测均值最高者的回报 − 高Q动作回报；在同一批噪声选优会使此估计偏乐观。'
            '预设的诊断门槛为亏损>=0.5且超过两倍配对标准误。它用于筛选机制，不能解释为多重比较校正后的统计检验。']
    for name,arm in result['arms'].items():
        lines+=['',name,'case | 状态 | 高Q/裕量/事后最佳编号 | 回报亏损 ± 配对标准误 | 完成率 高Q/裕量/事后按完成率选优']
        for r in arm['rows']:
            lines.append(f"{r['case']} | {r['kind']} | {r['chosen']}/{r['margin_choice']}/{r['best']} | "
                         f"{r['regret']:.4f} ± {r['paired_se']:.4f} | {r['completion']:.2f}/{r['completion_at_margin']:.2f}/{r['oracle_completion']:.2f}")
        for split in ('fit','validation'):
            group=[r for r in arm['rows'] if r['split']==split]
            lines.append(f"{split}: 平均亏损 {mean(r['regret'] for r in group):.4f}，"
                         f"相对裕量实际回报变化 {mean(r['gain_over_margin'] for r in group):+.4f}，"
                         f"高Q/裕量/最佳完成次数 {sum(round(r['completion']*4) for r in group)}/"
                         f"{sum(round(r['completion_at_margin']*4) for r in group)}/"
                         f"{sum(round(r['oracle_completion']*4) for r in group)}，三个分母各为 {len(group)*4}。")
        lines.append(f"train_02 亏损 {arm['focal']['regret']:.4f}, 预设门槛触发={arm['focal']['missed']}")
        lines.append(f"train05独立复核的两个动作：Q(2)−Q(0)={arm['confirmation_q_difference']:.3f}。")
        for split in ('fit','validation'):
            group=[r for r in arm['rows'] if r['split']==split]
            lines.append(f"{split} 四候选 MC目标 MAE (Q1/Q2/min): "+' / '.join(f"{mean(r['head_mc_mae'][k] for r in group):.3f}" for k in range(3)))
        for category in (('terminal_validation','historical_probes','terminal_fit') if 'terminal_fit' in arm else ('terminal_validation','historical_probes')):
            lines.append(category+'，分项绝对误差 MAE (Q1/Q2/min)')
            for label,row in arm[category].items():
                lines.append(f"{label} n={row['n']}: "+' / '.join(f"{row[key]['mae']:.4f}" for key in ('q1','q2','min')))
        if 'pass' in arm:lines.append('Critic 校准及排序联合验收: '+str(arm['pass']))
    c=result['confirmation']
    lines+=['',f"探索后独立复核 train_05 ordinary：固定动作0 vs 2，12组另取噪声，完成 {c['completions']}，"
               f"动作2减0的软回报差 {c['delta']:.4f} ± {c['se']:.4f} (标准误)，复核通过={c['passed']}。",
               f"原预设4噪声诊断达到门槛的轨迹 {result['primary_cases']}。train_05 后续用于复核，单列 train_07 作为修复未使用的安装。"]
    lines+=['',f"达到实质误排条件的不同执行轨迹 {result['recurring_cases']}",
            f"每个修复组 Critic 更新 {result['repair_updates_per_arm']}，Actor 更新 0。",
            '本次以标定模型原 DirectOnly 验收首步，有限候选仅用于离线评估和标注；所有已接受后续步均做几何审计。',
            '四次噪声与每类一个快照限制检出力。同一参考内多个状态不构成多个独立安装。原来的 30 个最终留出快照没有参与。']
    if (out/'frozen_selection_check.json').exists():
        selected=json.loads((out/'frozen_selection_check.json').read_text())
        lines.append('训练后按冻结的最高Q再测 train05 原先12个复核噪声，两修复权重所选动作编号 '+str(selected['choices']))
        for idx,rs in selected['runs'].items():
            lines.append(f"动作 {idx}: 完成 {sum(r['completed'] for r in rs)}/12，平均软回报 {mean(r['target'] for r in rs):.4f}。")
    if 'mc_absolute' in result['arms']:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        figure,axes=plt.subplots(1,2,figsize=(10,4.4),layout='constrained')
        palette=['#596674','#067a77','#a65224']
        for i,(name,arm) in enumerate(result['arms'].items()):
            x=[0,1,2]
            v=[mean(r['head_mc_mae'][2] for r in arm['rows'] if r['split']=='fit'),
               mean(r['head_mc_mae'][2] for r in arm['rows'] if r['split']=='validation'),
               arm['historical_probes']['reject']['min']['mae']]
            reg=[arm['focal']['regret']]+[mean(r['regret'] for r in arm['rows'] if r['case']==case)
                                   for case in ('train_05/traj_0001','train_07/traj_0001')]
            label=['Original 60k','Absolute returns','Absolute + contrast'][i]
            for ax,y in zip(axes,[v,reg]):
                ax.bar([k+.23*(i-1) for k in x],y,.22,label=label,color=palette[i])
        axes[0].set(yscale='log',ylabel='Mean absolute error (log scale)',title='Calibration of min-Q',
                    xticks=[0,1,2],xticklabels=['Fit returns','Validation returns','Validation rejects'])
        axes[1].set(ylabel='Mean missed soft return',title='Cost of selecting the highest min-Q',
                    xticks=[0,1,2],xticklabels=['train_02 focus','train_05','train_07'])
        axes[0].legend(fontsize=8)
        for ax in axes: ax.grid(axis='y',alpha=.16);ax.set_axisbelow(True)
        figure.savefig(out/'calibration_and_selection.png',dpi=150)
    (out/'report.txt').write_text('\n'.join(lines)+'\n')
if __name__=='__main__':main()
