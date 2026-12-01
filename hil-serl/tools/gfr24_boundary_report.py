"""Report the predeclared endpoint without selecting a checkpoint."""
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT=Path(__file__).resolve().parents[2]
OUT=ROOT/'outputs/gfr_native_critic_boundary_coverage_20261128'
ARMS=['old_data','boundary_augmented']
SEEDS=[2111,2112,2113]

def main():
    raw=json.loads((OUT/'result.json').read_text());assert raw['completed']
    data=json.loads((OUT/'data_report.json').read_text())
    with np.load(OUT/'augmentation.npz') as aug, np.load(ROOT/'outputs/gfr_native_hilserl_critic_qualification_20261128/dataset.npz') as original:
        key=lambda o,a:np.r_[o,a].tobytes()
        existing={key(o,a) for p in ['fit_prior','fit_online'] for o,a in zip(original[p+'_observations'],original[p+'_actions'])}
        added=[key(o,a) for o,a in zip(aug['observations'],aug['actions'])]
        data['augmentation_unique_rows']=len(set(added));data['augmentation_rows_already_in_old_pool']=sum(k in existing for k in added)
        data['augmentation_new_unique_rows']=len(set(added)-existing)
    rows={(r['seed'],r['arm']):r for r in raw['results']}
    measures=[('original','fit_reject'),('original','fit_success'),('augmentation','reject'),
        ('later','seen_installation'),('later','unseen_installation'),
        ('original','validation_reject'),('original','validation_success'),('original','regression_reject')]
    summary={}
    for source,group in measures:
        key=source+'/'+group;summary[key]={}
        for arm in ARMS:
            summary[key][arm]={}
            for head in ['q1','q2','min']:
                vals=np.array([rows[s,arm]['evaluations'][-1][source][group][head]['mae'] for s in SEEDS])
                base=np.array([rows[s,arm]['evaluations'][0][source][group][head]['mae'] for s in SEEDS])
                summary[key][arm][head]=dict(mean=float(vals.mean()),min=float(vals.min()),max=float(vals.max()),seeds=vals.tolist(),baseline=float(base.mean()))
            summary[key][arm]['n']=rows[SEEDS[0],arm]['evaluations'][-1][source][group]['n']
    paired={}
    for key,r in summary.items():
        old=np.asarray(r['old_data']['min']['seeds']);new=np.asarray(r['boundary_augmented']['min']['seeds'])
        paired[key]=dict(new_minus_old=(new-old).tolist(),mean_difference=float((new-old).mean()),
            relative_reduction=float(1-new.mean()/old.mean()),all_seeds_improved=bool(np.all(new<old)))
    primary=paired['later/seen_installation'];success=paired['original/validation_success']
    signal=primary['relative_reduction']>=.2 and primary['all_seeds_improved'] and success['mean_difference']<=.1
    gates={arm:sum(rows[s,arm]['evaluations'][-1]['terminal_gate']['passed'] for s in SEEDS) for arm in ARMS}
    calibration_direction={}
    for arm in ARMS:
        finals=[rows[s,arm]['evaluations'][-1] for s in SEEDS]
        calibration_direction[arm]=dict(
            validation_success_q_mean=float(np.mean([r['original']['validation_success']['min']['prediction_mean'] for r in finals])),
            validation_reject_q_mean=float(np.mean([r['original']['validation_reject']['min']['prediction_mean'] for r in finals])),
            validation_nonterminal_q_mean=float(np.mean([r['nonterminal']['validation']['q_min_mean'] for r in finals])),
            validation_nonterminal_td_mse=float(np.mean([r['nonterminal']['validation']['td_mse'] for r in finals])))
    cases={}
    for case in rows[SEEDS[0],ARMS[0]]['evaluations'][-1]['later']:
        if '/' not in case:continue
        cases[case]={arm:dict(n=rows[SEEDS[0],arm]['evaluations'][-1]['later'][case]['n'],
            mean_mae=float(np.mean([rows[s,arm]['evaluations'][-1]['later'][case]['min']['mae'] for s in SEEDS]))) for arm in ARMS}
    result=dict(summary=summary,paired=paired,exploratory_signal_passed=signal,terminal_gate_pass_counts=gates,calibration_direction=calibration_direction,
        later_case_breakdown=cases,data=data,actor_updates=0,actor_training_unlocked=False,
        source_hashes_unchanged=raw['source_hashes_unchanged'],native_noise_matched=raw['native_noise_matched'])
    (OUT/'analysis.json').write_text(json.dumps(result,indent=2)+'\n')
    names=['旧训练拒绝','旧训练成功终止','新增边界训练拒绝','新状态/已见安装拒绝','新状态/未见安装拒绝','原跨安装验证拒绝','原跨安装验证成功终止','原60k成功120k失败拒绝']
    lines=['冻结Actor：固定更新预算下的边界覆盖对照','2026-11-28','',
        '两组配对从各采样种子的B10000 checkpoint恢复，均追加10000次Critic更新，累计20000。Actor/温度更新0；全部神经计算CUDA。原版网络、输入、gamma=.97、奖励、TD损失和优化器不变。',
        '三次采样续训共享同一最初网络来源，不是三次独立从零训练。主结果固定为20000，不挑中间最优checkpoint。',
        '旧数据对照继续B采样。新增边界组保留相同64拒绝/64成功终止/128非终止及128prior/128online，仅将online的32个拒绝和16个非终止槽位替换为新增边界转移。新增池按案例/约束组合均衡抽样；该干预包括数据覆盖与类内覆盖权重，不是单纯增加文件行数。',
        f"数据：{data['anchors']}个训练安装锚点，{data['labels']}条转移，其中通过{data['accepted_labels']}、拒绝{data['rejected_labels']}；{data['checker_calls']}次原checker调用。",
        f"494条中相对原训练池新增的唯一状态-动作数为{data['augmentation_new_unique_rows']}，已有转移重复{data['augmentation_rows_already_in_old_pool']}条；不把所有494条都宣称为新经验。",
        f"独立后期探针：旧40k–60k中的{data['later_probe_count']}条拒绝；与训练状态及状态-动作精确重复均为0。原安装留出与94条退化轨迹探针保留。未使用原30个正式留出状态。",
        '原20k–40k诊断中的部分训练安装状态现已进入训练，不再当作独立验证；时间窗隔离不等于任务/策略分布完全独立。',
        '', '最终MAE（min双Q，三个采样种子均值；括号为范围，非置信区间）',
        '类别 | n | 起点B10000 | 旧数据继续 | 补边界继续']
    for (source,group),name in zip(measures,names):
        s=summary[source+'/'+group];old=s['old_data']['min'];new=s['boundary_augmented']['min']
        lines.append(f"{name} | {s['old_data']['n']} | {old['baseline']:.4f} | {old['mean']:.4f} [{old['min']:.4f},{old['max']:.4f}] | {new['mean']:.4f} [{new['min']:.4f},{new['max']:.4f}]")
    lines.extend(['',f"预设探索信号：{signal}。新状态/已见安装相对旧数据MAE下降{primary['relative_reduction']*100:.2f}%；三种子均改善={primary['all_seeds_improved']}；原验证成功MAE差={success['mean_difference']:+.4f}。",
        f"完整原终止门槛通过：旧数据{gates['old_data']}/3，补边界{gates['boundary_augmented']}/3。终止验收不等于非终止价值或动作排序合格，Actor仍锁定。",
        f"验证成功平均Q：旧数据{calibration_direction['old_data']['validation_success_q_mean']:.4f}，补边界{calibration_direction['boundary_augmented']['validation_success_q_mean']:.4f}，真实目标约+1.006。成功低估变严重；该退化在两个独立Q头均存在。",
        '本轮结论：边界数据及其覆盖采样改善了未见拒绝点的校准，但没有同时保住未见成功状态。训练成功点依然拟合良好，不是已知成功标签全部遗忘。不能将拒绝误差下降直接解释为价值排序或失败/成功区分已经正确，也不能排除部分收益来自更广泛的Q下移。',
        '非终止Q也下移；其TD残差是自举一致性诊断，并非真实回报误差。当前证据不能把退化唯一归因为数据覆盖、输入表达或梯度冲突。',
        '', '逐案例新状态拒绝：'])
    for case,r in cases.items():lines.append(f"{case}: n={r['old_data']['n']}; old={r['old_data']['mean_mae']:.4f}, boundary={r['boundary_augmented']['mean_mae']:.4f}")
    lines.extend(['', '解释范围：',
        '若新状态误差改善，说明此固定预算下的边界覆盖干预有用，但不能由一次组合干预宣布数据覆盖是唯一或占比最大的根因。',
        '若仍不能通过，不代表(s,a)表示或黑盒网络已经触顶。边界范围、正负采样、共享TD干扰、冻结随机后续Actor、局部梯度与优化预算仍可能限制效果。',
        '非终止动作仅使用原始一步TD目标，未把“通过checker”误写为固定高Q标签。可行动作召回率69.6%/93.2%来自此前gfr_coverage_local的narrow_original/broad_original轨迹验证；相应false_accept_rate为39.18%/37.80%。召回提升不等于可行边界已可靠，不能与本轮终止MAE直接比较。',
        '新增边界由局部线段二分获得，不声称整个动作集合凸或保证动作鲁棒半径。所有候选均经过原DirectOnly验收，beta=1，无投影执行。',
        '当前并未训练Actor，也未运行新完整任务成功率评测，因此不能把Critic误差改善写成RL成功率改善。',
        '', '原始文件：protocol.json、training_protocol.json、data_report.json、anchors.json、augmentation_metadata.json、result.json、各seed/arm逐检查点。comparison.png为完整学习曲线。'])
    (OUT/'report.txt').write_text('\n'.join(lines)+'\n')
    fig,axes=plt.subplots(2,2,figsize=(11,8))
    plots=[('later','seen_installation','New states / seen installation'),('later','unseen_installation','New states / unseen installation'),
        ('original','validation_reject','Original validation rejects'),('original','validation_success','Original validation successes')]
    for ax,(source,group,title) in zip(axes.flat,plots):
        for arm,color,label in [('old_data','#417ba8','Old data'),('boundary_augmented','#d9822b','Boundary coverage')]:
            rr=[rows[s,arm]['evaluations'] for s in SEEDS];steps=[r['updates'] for r in rr[0]]
            yy=np.array([[r[source][group]['min']['mae'] for r in seq] for seq in rr])
            ax.plot(steps,yy.mean(0),'-o',label=label,color=color);ax.fill_between(steps,yy.min(0),yy.max(0),color=color,alpha=.15)
        ax.set_title(title);ax.set_xlabel('Total Critic updates');ax.set_ylabel('Terminal Q MAE');ax.grid(alpha=.2);ax.legend(fontsize=9)
    fig.suptitle('Frozen Actor, same update budget; mean and range of 3 paired sampling continuations')
    fig.tight_layout();fig.savefig(OUT/'comparison.png',dpi=160);plt.close(fig)
    print('\n'.join(lines[:23]),flush=True)

if __name__=='__main__':main()
