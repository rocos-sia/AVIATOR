"""Summarize frozen diagnostics; no training or model imports."""
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / 'outputs/gfr_boundary_critic_mechanism_audit_20261128'
RUN = ROOT / 'outputs/gfr_native_critic_boundary_coverage_20261128'


def main():
    read = lambda p: json.loads(p.read_text())
    m = read(OUT/'mechanisms.json')
    s = read(OUT/'sampling.json')
    c = read(OUT/'continuation_probe.json')
    run = read(RUN/'result.json')
    rows = m['rows']
    arms = ['old_data', 'boundary_augmented']
    steps = [10000, 12500, 15000, 20000]
    def avg(arm, step, f):
        return float(np.mean([f(r) for r in rows if r['arm']==arm and r['updates']==step]))
    pair = {}
    for name in ['later_seen_reject', 'validation_reject']:
        pair[name] = {a: dict(
            reject=avg(a,20000,lambda r:r['q'][name]['min']['mean']),
            accepted=avg(a,20000,lambda r:r['pairs'][name]['accepted']['min']['mean']),
            margin=avg(a,20000,lambda r:r['pairs'][name]['margin']['min']['mean']),
            reject_mae=avg(a,20000,lambda r:r['q'][name]['min']['absolute_error']['mean'])) for a in arms}
    unused = {}
    for a in arms:
        rr=[r['evaluations'][-1]['augmentation']['success']['min'] for r in run['results'] if r['arm']==a]
        unused[a]={k:float(np.mean([v[k] for v in rr])) for k in ['mae','prediction_mean','target_mean']}
    new = dict(np.load(RUN/'augmentation.npz'))
    ids=np.flatnonzero((new['terminals'][:,0]==1)&(new['rewards'][:,0]>0))
    cnt=np.load(OUT/'sampling_counts.npz')
    assert len(ids)==4 and all(np.all(cnt[f'{seed}_new'][ids]==0) for seed in [2111,2112,2113])
    meta=read(RUN/'augmentation_metadata.json')
    grad=[]
    for r in rows:
        if r['arm']=='boundary_augmented' and r['updates'] in [10000,12500,20000]:
            g=r['gradient_interactions']['hidden']
            grad.append(dict(seed=r['seed'],updates=r['updates'],
                new_reject_vs_validation_success=g['pair_cosines']['new_reject__audit_validation_success'],
                total_vs_validation_success=g['validation_success_vs_total_cos'],
                old_objective_vs_validation_success=g['validation_success_vs_old_objective_cos'],
                replacement_vs_validation_success=g['validation_success_vs_replacement_delta_cos'],
                replacement_validation_loss_descent_derivative=g['validation_loss_replacement_descent_derivative'],
                group_validation_descent_derivatives=g['group_validation_descent_derivatives']))
    summary=dict(paired_q=pair,unused_new_success=dict(indices=ids.tolist(),metadata=[meta[i] for i in ids],estimates=unused),
        gradients=grad,next_step_reject_fraction=c['weighted_next_step_reject_fraction'],
        actual_sampling=s['results'],actor_updates=0,critic_updates=0,
        source_hashes_unchanged=m['source_hashes_unchanged'] and s['source_hashes_unchanged'])
    assert summary['source_hashes_unchanged']
    (OUT/'analysis.json').write_text(json.dumps(summary,indent=2)+'\n')

    lines=['AVIATOR GFR25：补边界 Critic 的冻结机制诊断（2026-11-28）',
    '', '范围与结论',
    '诊断 GFR24 的旧数据/补边界配对续训，三个采样种子，额外更新 10000 次。本次只读取 24 个 checkpoint，Actor/Critic 更新均为 0；神经计算与梯度在 CUDA 完成，几何验收在 CPU 完成。源数据、checkpoint 与原版源码哈希不变。原 30 个留出状态未使用。',
    '主要证据支持：拒绝值改善伴随同状态动作 Q 的共同下移；新增拒绝监督与验证成功监督存在强局部梯度冲突。成功终止采样频次减少、终止 bootstrap 污染、双 Q 分歧单独造成退化，均不受本轮证据支持。另发现成功覆盖未同步扩充：4 条新增成功终止转移未进入采样。',
    '', '1. 同状态 Q 与 Margin（以下均为三种子 min(Q1,Q2) 均值）']
    for name,p in pair.items():
        lines.append(name)
        for a,v in p.items():lines.append(f"  {a}: reject={v['reject']:.6f}, accepted={v['accepted']:.6f}, margin={v['margin']:.6f}, reject_MAE={v['reject_mae']:.6f}")
    lines += ['已见安装 582 对：两类动作都降低的比例，各种子约 94%–97%；跨安装 264 对约 85%–94%。存在一定动作差异学习，但共同下移幅度远大于平均 Margin 改善。并非所有状态的全局常数平移。',
    '接受动作匹配同一观测的实际教师执行记录，通常为非终止；没有独立长期回报标签，Margin 增大不等于排序正确，也不能要求每个可行动作的 Q 必然高于立即失败。',
    '', '2. 采样与成功覆盖',
    '按原 RNG/代码确定性重放 10000 个 batch（不是训练时另存的 batch 日志）：每种子两组各 640000 次成功终止采样，5 条 prior + 4 条 online；逐条出现次数完全相同。prior 非终止 960000 次不变；旧 online 拒绝 640000→320000，新拒绝 320000；旧 online 非终止 320000→160000，新非终止 160000。',
    '进度>=0.95 的旧 online 非终止曝光约减半，但 prior 不减，新数据补入约 1.74 万次末段曝光。因此不是总体末段数量下降；末段不等于当前冻结策略下的高回报。详细逐种子统计见 sampling.json。',
    '新增 494 条转移：250 拒绝、240 非终止接受、4 成功终止。新增采样分支只取拒绝/非终止，4 条成功终止采样均为 0。来自 train_05/traj_0000 和 train_01/traj_0000 的两个状态。保持原成功计数的控制设计，也留下了新成功边界覆盖缺口。',
    f"这 4 条目标均值 {unused['old_data']['target_mean']:.6f}；旧数据组预测 {unused['old_data']['prediction_mean']:.6f}，补边界组 {unused['boundary_augmented']['prediction_mean']:.6f}。重复采样旧成功样本不能替代新成功覆盖；不能据此认定只加这 4 条就能修好。",
    '', '3. TD target 与双 Q',
    '原始目标 y=reward+0.97*mask*min(target_Q1,target_Q2)，不含 entropy backup。所有被审计终止样本目标严格等于奖励；成功目标约 +1.0057，不存在负值直接 bootstrap 到终止目标。',
    '固定新非终止探针的平均 TD target：旧数据组约 -5.264，补边界组 -7.902；末段 prior 约 -0.931→-3.197，末段 online -1.655→-3.534。负值传播确实存在，但目标随模型改变，这不是相对真实回报的误差。',
    '新非终止 min 相对双头均值的 target 降幅：旧组约 0.147、补边界约 0.139，并未变大。验证成功点双头差约 0.306→0.465，对 min 的额外影响约 0.080，远小于成功 Q 的约 1.745 下移；两头本身都在下降。',
    f"本轮原版 Critic 资格实验使用冻结、随机初始化 native Actor，后续并非教师。240 条新非终止转移各采 4 个相同策略噪声动作，共 960 次实际 DirectOnly 检查：下一步拒绝原始比例 {c['raw_next_step_reject_fraction']:.2%}，按新采样桶权重为 {c['weighted_next_step_reject_fraction']:.2%}。所以接受动作后仍有明显失败风险，负非终止 Q 可能部分合理。这只是一步检查，不能证明 -7.902 准确，也不是完整任务成功率。",
    '', '4. 梯度干扰',
    '在补边界前的同一 10000 checkpoint，新拒绝 loss 与验证成功 loss 的隐藏层梯度余弦：']
    for g in grad:
        if g['updates']==10000:lines.append(f"  seed {g['seed']}: {g['new_reject_vs_validation_success']:.6f}; 替换采样目标的验证 loss 一阶下降导数 {g['replacement_validation_loss_descent_derivative']:.3f}（正号表示局部恶化）。")
    lines += ['在相同参数上代入两种采样权重，补边界目标与验证成功梯度平均余弦约 -0.793，而旧目标约 -0.102。新增拒绝分量有较强局部损害；新增非终止分量在此处反而有利于验证成功拟合，不能把所有负 target 一概认定为有害。',
    '到最终 20000 checkpoint，新增拒绝分量仍冲突，但总训练梯度对验证成功 loss 的余弦为 +0.664/+0.676/+0.773，局部方向已经有利。因此不能说全程所有更新都压坏成功，更不能用一次原始 SGD 梯度解释完整 Adam 训练。要量化因果贡献仍需受控消融。',
    '原版参数布局：两个 ensemble MLP 隐藏层参数分别存储，但各自跨样本共享；最终 Dense 读出由 ensemble 共用。Actor 不与 Critic 共用这些隐藏层。本报告隐藏层余弦拼接两个 MLP 参数，读出层结果另见 mechanisms.json。并无证据要求成功/失败特征必须正交。',
    '', '5. 能确定与不能确定的原因',
    '能确定：原成功样本记忆良好，但新成功状态被错误外推为低价值；补边界后的 Q 变化包含显著同状态共同下移；拒绝监督与未见成功监督存在先于退化的局部梯度干扰；成功覆盖没有随新拒绝区域一起扩大。',
    '已排除本轮所检查的解释：成功终止被采样数量挤掉；终止 mask 导致成功负 bootstrap；仅 twin-min 分歧变大造成成功 Q 下降。',
    '未确定：新拒绝监督与非终止自举各自对累计 Adam 退化的贡献；完整 Q^pi 的真实同状态动作排序；补充成功边界数据是否足够；当前输入是否缺失决定验收的几何信息。补样本不奏效也不能直接推出黑盒(s,a)达到表达上限。',
    '三个种子为配对续训采样种子，不是三个独立网络初始化；验证成功仅12条；新增4成功只有两个状态。验证梯度只用于诊断，没有参与训练或调参。',
    '', '建议的下一步（未执行）',
    '保持 Actor 冻结。首先修正训练数据利用方案：在相同成功槽位内比较旧9成功与覆盖训练安装新成功边界的样本池，不加入验证成功点。再用同起点/同预算分别替换新拒绝、新非终止、两者同时，区分梯度干扰与自举传播。合格门槛仍同时包括成功/拒绝终止误差及有可信回报标签的同状态排序；不直接启动 Actor。']
    (OUT/'report.txt').write_text('\n'.join(lines)+'\n')

    fig,axs=plt.subplots(2,2,figsize=(12,8),layout='constrained')
    colors=['#3b82b5','#e47935']
    ax=axs[0,0]
    labs=['Seen reject','Seen accepted','Unseen reject','Unseen accepted']
    for j,a in enumerate(arms):
        values=[pair[n][a][kind] for n in pair for kind in ['reject','accepted']]
        ax.bar(np.arange(4)+(j-.5)*.36,values,width=.36,label=a,color=colors[j])
    ax.set(xticks=np.arange(4),xticklabels=labs,ylabel='Mean min Q',title='Paired actions: mostly common downward shift')
    ax.axhline(-10,color='gray',ls=':',lw=1);ax.legend(fontsize=8)
    ax=axs[0,1]
    for a,col in zip(arms,colors):
        vals=[avg(a,t,lambda r:r['q']['validation_success']['min']['mean']) for t in steps]
        ax.plot(np.array(steps)/1000,vals,'o-',color=col,label=a)
    ax.axhline(1.0057,color='gray',ls='--',label='terminal target')
    ax.set(xlabel='Total Critic updates (k)',ylabel='Mean min Q',title='12 validation successes: target stays positive');ax.legend(fontsize=8)
    ax=axs[1,0]
    for a,col in zip(arms,colors):
        vals=[avg(a,t,lambda r:r['targets']['new_nonterminal']['weighted_target_mean']) for t in steps]
        ax.plot(np.array(steps)/1000,vals,'o-',color=col,label=a)
    ax.set(xlabel='Total Critic updates (k)',ylabel='TD target mean',title='Nonterminal targets: frozen random Actor');ax.legend(fontsize=8)
    ax=axs[1,1]
    for j,(step,key,label) in enumerate([(10000,'new_reject_vs_validation_success','Initial new-reject gradient'),(20000,'total_vs_validation_success','Final total gradient')]):
        vals=[g[key] for g in grad if g['updates']==step]
        ax.bar(np.arange(3)+(j-.5)*.36,vals,width=.36,color=colors[j],label=label)
    ax.axhline(0,color='gray',lw=1)
    ax.set(xticks=np.arange(3),xticklabels=['2111','2112','2113'],ylim=(-1,1),ylabel='Cosine with validation-success gradient',title='Local interference changes during training')
    ax.legend(fontsize=8)
    fig.suptitle('GFR25 frozen audit | No Actor / Critic updates | Three paired sampling seeds')
    fig.savefig(OUT/'diagnosis.png',dpi=160);plt.close(fig)
    print(OUT/'report.txt')


if __name__=='__main__':main()
