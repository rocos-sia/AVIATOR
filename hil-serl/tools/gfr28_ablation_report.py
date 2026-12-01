"""Report independent input-feature / pairwise-loss interventions."""
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT=Path(__file__).resolve().parents[2]
OUT=ROOT/'outputs/gfr_critic_feature_margin_ablation_20261128'
ARMS=['control','features_only','margin_only']
LABELS=['TD control','Geometry features only','Margin loss only']
METRICS={
    'fit_success':('original','fit_success'),'fit_reject':('original','fit_reject'),
    'success_coverage':('extra','success_coverage'),'new_reject':('extra','new_reject'),
    'validation_success':('original','validation_success'),'validation_reject':('original','validation_reject'),
    'later_success_seen':('extra','later_success_seen'),'later_success_unseen':('extra','later_success_unseen'),
    'later_reject_seen':('extra','later_reject_seen'),'later_reject_unseen':('extra','later_reject_unseen'),
    'regression_reject':('original','regression_reject')}

def main():
    result=json.loads((OUT/'result.json').read_text());assert result['completed'] and result['actor_updates']==0
    runs=result['results'];final={(r['arm'],r['seed']):r['evaluations'][-1] for r in runs}
    fr=json.loads((OUT/'feature_report.json').read_text());summary={};effects={}
    watched=['validation_success','validation_reject','later_success_seen','later_success_unseen','later_reject_seen','later_reject_unseen','regression_reject']
    for arm in ARMS:
        ee=[final[arm,s] for s in [2111,2112,2113]]
        summary[arm]=dict(local_gate_passes=sum(e['local_gate'] for e in ee),global_gate_passes=sum(e['terminal_gate']['passed'] for e in ee),pairs=[],metrics={})
        for i in range(2):
            pp=[e['pairs'][i] for e in ee]
            summary[arm]['pairs'].append(dict(positive_index=pp[0]['positive_index'],target_margin=pp[0]['target_margin'],
                heads={h:{k:float(np.mean([p['heads'][h][k] for p in pp])) for k in pp[0]['heads'][h]} for h in ['q1','q2','min']},
                positive_twin_gap=float(np.mean([p['positive_twin_gap'] for p in pp])),negative_twin_gap=float(np.mean([p['negative_twin_gap'] for p in pp])),
                per_seed_passes=[p['passed'] for p in pp],per_seed_heads=[p['heads'] for p in pp]))
        for name,(section,key) in METRICS.items():
            vv=[e[section][key] for e in ee]
            summary[arm]['metrics'][name]=dict(n=vv[0]['n'],heads={h:{k:float(np.mean([v[h][k] for v in vv])) for k in ['mae','p95_abs','prediction_mean','target_mean']} for h in ['q1','q2','min']},
                twin_abs_gap_mean=float(np.mean([v['twin_abs_gap_mean'] for v in vv])),per_seed_min_mae=[v['min']['mae'] for v in vv])
        summary[arm]['gradient_cosines_final']=np.mean([e['terminal_mse_hidden_gradient_cosines'] for e in ee],axis=0).tolist()
    for arm in ARMS[1:]:
        effects[arm]={}
        for name,(section,key) in METRICS.items():
            delta=[final[arm,s][section][key]['min']['mae']-final['control',s][section][key]['min']['mae'] for s in [2111,2112,2113]]
            effects[arm][name]=dict(mean_delta=float(np.mean(delta)),paired_deltas=delta,improved_seeds=sum(x<0 for x in delta),no_harm_seeds=sum(x<=.1 for x in delta))
        summary[arm]['no_harm_all_watched_groups_all_seeds']=all(effects[arm][k]['no_harm_seeds']==3 for k in watched)
    mean_ms=sum(r['seconds'] for r in fr['timing'])/fr['unique_states']*1000
    analysis=dict(summary=summary,paired_effects=effects,feature_preparation_mean_ms=mean_ms,
        actor_updates=0,temperature_updates=0,source_hashes_unchanged=result['source_hashes_unchanged'],heldout30_used=False,
        limits='Two boundary training states only. Three paired sampling seeds, one original neural init.12validation successes and12later successes, not broad generalization. Features use extra calibrated geometry/analytic computation. Margin weight .1 fixed, no hyperparameter search. No combined arm; no Actor improvement demonstrated.')
    (OUT/'analysis.json').write_text(json.dumps(analysis,indent=2)+'\n')
    lines=['AVIATOR GFR28：显式边界特征与 pairwise/margin 损失独立对照',
        '2026-11-28；9次CUDA训练完成，Actor和温度始终冻结。',
        '', '结果判断',
        '两种干预产生了不同作用，但没有任何一组在三个种子中通过完整局部+全局门槛，Actor继续冻结。',
        '几何特征组：验证拒绝MAE约2.566→0.655，后续已见/跨安装拒绝约1.071→0.245、3.243→0.911，三个种子都改善。净空边界差值约10.868，但关节上限边界仍仅3.321。后续已见安装成功MAE约1.270→1.891，三个种子都退化，不能称为无损修复。',
        'Margin组：min-Q下两组训练边界差值约11.050、11.009，但正例逐种子绝对误差仍约0.743/0.633，且出现严重头间分歧。seed2112净空边界Q1正/负约+13.875/+7.082，Q2约+0.849/-10.041；min几乎只展示较好Q2，掩盖了Q1失真。',
        'Margin组后续已见安装拒绝MAE约1.071→1.473，成功约1.270→1.625，三个种子都退化。差值监督没有消除绝对值漂移与跨状态干扰；单一lambda=.1结果不能推广到所有margin方法。',
        '这些结果不支持先前“原(s,a)网络无法表达约11分局部差值”的强断言，因为不加几何输入的Margin组已经在部分头上拟合出该差值。但同时学准所有头的绝对终止值及其他状态，仍未解决。暂不叠加两种方法，也不启动Actor。',
        '', '受控设计',
        '每组三个配对采样种子，从相同B10000恢复（原参数、目标网络、Adam、RNG），新增10000次Critic更新，到固定20000验收。不从本轮中途或上一轮最佳checkpoint挑起点。',
        '全部使用GFR27同批配平的相同批次、数据、正负曝光及随机噪声；64成功/64拒绝/128非终止。两个严格同状态终止动作对，无新增示范或候选标签。验证数据不训练，原30留出状态不使用。',
        'control：原TD-MSE；features_only：仅增加3个线性化几何裕量输入，TD-MSE不改；margin_only：原输入+TD-MSE+0.1*终止动作对价值差MSE，不加几何特征。没有二者结合组。',
        '三个网络均256x256Tanh+LayerNorm，并预留3个额外Critic输入槽。共多1536个第一层参数，三组分配数量相同；control/margin槽位恒零，features填入裕量。新参数及对应Adam/target行零初始化；旧参数、Adam历史及Actor128维接口保持不变。初始Q与原checkpoint差异约2.3e-6。上游源码未修改，实验适配器另存。',
        'Margin损失只使用当前batch同时出现的正负对，对两个Q头分别监督(Qpos-Qneg)≈(Rpos-Rneg)，权重0.1事先固定。监督是精确终止奖励差约11.006，而非把任意非终止可行动作规定成高Q。',
        '', '几何特征定义和限制',
        '由当前观测x,q,xdot,零空间基和标定估计模型构造：28个一步线性化关节位置平面、当前最近2个cloud/wall净空平面、28个速度平面。对任意候选动作求三类最小裕量，分别除.001rad/.0001m/.05rad/s后asinh并截断到±20。物理尺度预先固定，没有按标签拟合边界。',
        '不读取checker通过标志、奖励、教师动作或真实next_state来构造特征。额外使用了墙面等标定模型信息，因此它不只是原128维输入的纯重编码，也不是仅改变损失。使用model而非true_model。',
        f"预计算{fr['unique_states']}个唯一状态，CPU平均{mean_ms:.3f}ms/状态；两组目标边界的四个点符号正确。这是离线特征准备成本，不是端到端部署时延。任意动作的特征在JAX中从缓存平面计算，未来Actor随机动作也使用同样函数，不复用教师动作特征。",
        '近似不覆盖所有碰撞对、swept路径和有限步非线性效应，不能替代原checker。即使Critic改善，也未证明Actor能吸收额外几何信息或部署更快。',
        '', '最终边界动作结果（三种子均值，目标正≈+1.006/负≈-10；Margin≈11.006）']
    for arm in ARMS:
        lines.append(arm)
        for p in summary[arm]['pairs']:
            lines.append(f"  positive_index={p['positive_index']}; per_seed_pass={p['per_seed_passes']}; twin_gap={p['positive_twin_gap']:.5f}/{p['negative_twin_gap']:.5f}")
            for h,v in p['heads'].items():lines.append(f"    {h}: positive={v['positive']:.5f},negative={v['negative']:.5f},margin={v['margin']:.5f}; abs_error={v['positive_abs_error']:.5f}/{v['negative_abs_error']:.5f}; margin_error={v['margin_abs_error']:.5f}")
    lines += ['', '全局 min-Q MAE（三种子均值）','metric | '+' | '.join(ARMS)]
    for name in METRICS:lines.append(name+' | '+' | '.join(f"{summary[a]['metrics'][name]['heads']['min']['mae']:.5f}" for a in ARMS))
    for a in ARMS:lines.append(f"{a}: local_gate={summary[a]['local_gate_passes']}/3; original_global_gate={summary[a]['global_gate_passes']}/3; terminal_MSE_gradient_cosines={summary[a]['gradient_cosines_final']}")
    lines += ['', '逐种子配对变化（相对新control；负数为MAE改善）']
    for a,d in effects.items():
        lines.append(a+f" no_harm_all={summary[a]['no_harm_all_watched_groups_all_seeds']}")
        for name,v in d.items():lines.append(f"  {name}: delta={v['mean_delta']:+.5f}; paired={v['paired_deltas']}; improved={v['improved_seeds']}/3; increase<=.1={v['no_harm_seeds']}/3")
    lines += ['', '验收与解释边界',
        '局部门槛：每对、每头及min，成功绝对误差<=.25、拒绝<=1、Margin误差<=1。全局仍用原terminal_gate；同时检查验证12成功、264拒绝、582/378后续拒绝、8/4后续成功及94原退化拒绝。无退化开发诊断为每种子每组MAE增加<=.1，不能只看平均值。',
        'Margin拉开并不等于两侧都估准；正负两侧共同偏移也可能满足差值损失，所以必须同时检查校准。几何组改善也不能归因于单纯网络变大，因为信息和解析计算是主动引入的干预。',
        '两组边界都是反复分析的开发训练点，不构成新状态泛化。三个种子为配对采样续训而非独立神经初始化。原验证集已被多轮开发诊断使用，因此不是一次性最终论文测试集。',
        '梯度余弦来自单独的精确终止MSE，未混入margin辅助损失，只用于检查两侧拟合方向；不等同于完整Adam优化轨迹。',
        'MSE梯度余弦从负变正可能只因两侧残差变为同号（例如两者同时低估），而非特征解耦或边界真正学准。不能用余弦转正替代逐头校准。',
        '本轮不训练Actor，不直接证明策略成功率、无需重训跨安装部署或在线提速。单一物理尺度、lambda=.1和固定预算失败，不能证明该方法家族无效；本轮也不做额外调参或叠加两种方法。']
    (OUT/'report.txt').write_text('\n'.join(lines)+'\n')
    fig,axs=plt.subplots(2,3,figsize=(15,8),layout='constrained');colors=['#777777','#377eb8','#e08036']
    for i,title in enumerate(['Clearance boundary','Joint-limit boundary']):
        ax=axs[0,i]
        for j,(a,col,label) in enumerate(zip(ARMS,colors,LABELS)):
            p=summary[a]['pairs'][i]['heads']['min'];ax.bar(np.array([0,1])+(j-1)*.24,[p['positive'],p['negative']],width=.24,color=col,label=label)
        ax.axhline(1.006,color='green',ls=':',lw=1);ax.axhline(-10,color='red',ls=':',lw=1)
        ax.set(xticks=[0,1],xticklabels=['Success','Reject'],ylabel='Mean min Q',title=title)
    axs[0,0].legend(fontsize=7)
    ax=axs[0,2]
    for j,(a,col) in enumerate(zip(ARMS,colors)):ax.bar(np.arange(2)+(j-1)*.24,[p['heads']['min']['margin'] for p in summary[a]['pairs']],width=.24,color=col)
    ax.axhline(11.006,color='green',ls=':');ax.set(xticks=[0,1],xticklabels=['Clearance','Joint limit'],ylabel='Success Q - Reject Q',title='Exact terminal margin')
    for ax,name,title in zip(axs[1],['validation_success','validation_reject','later_reject_seen'],['Validation success (12)','Validation reject (264)','Later seen-install reject (582)']):
        section,key=METRICS[name]
        for a,col in zip(ARMS,colors):
            vals=np.array([[e[section][key]['min']['mae'] for e in r['evaluations']] for r in runs if r['arm']==a]);x=np.array([10,12.5,15,20])
            ax.plot(x,vals.mean(0),'o-',color=col,ms=3);ax.fill_between(x,vals.min(0),vals.max(0),color=col,alpha=.1)
        ax.set(xlabel='Total Critic updates (k)',ylabel='min-Q MAE',title=title)
    fig.suptitle('GFR28 | Independent feature / margin ablation | Frozen Actor | Shade: 3 paired sampling seeds')
    fig.savefig(OUT/'comparison.png',dpi=160);plt.close(fig)
    # Per-head view is essential: min-Q hides the seed2112 margin-arm outlier.
    fig,axs=plt.subplots(2,3,figsize=(13,8),layout='constrained')
    for j,arm in enumerate(ARMS):
        for i,title in enumerate(['Clearance','Joint limit']):
            ax=axs[i,j]
            for seed,col in zip([2111,2112,2113],['#377eb8','#e08036','#39a88d']):
                pair=final[arm,seed]['pairs'][i]
                for h,style in [('q1','o-'),('q2','x--')]:
                    ax.plot([0,1],[pair['heads'][h]['positive'],pair['heads'][h]['negative']],style,color=col,label=f'{seed} {h}',ms=4)
            ax.axhline(1.006,color='green',ls=':',lw=1);ax.axhline(-10,color='red',ls=':',lw=1)
            ax.set(xticks=[0,1],xticklabels=['Success','Reject'],ylim=(-14,16),ylabel='Q prediction',title=title+' | '+LABELS[j])
    axs[0,0].legend(fontsize=7,ncol=2)
    fig.suptitle('GFR28 per-head terminal calibration | Solid Q1, dashed Q2 | Targets +1.006 / -10')
    fig.savefig(OUT/'head_calibration.png',dpi=160);plt.close(fig)
    print(json.dumps({a:dict(pairs=[p['heads']['min'] for p in summary[a]['pairs']],local=summary[a]['local_gate_passes'],global_gate=summary[a]['global_gate_passes'],metrics={k:v['heads']['min']['mae'] for k,v in summary[a]['metrics'].items()}) for a in ARMS},indent=2))

if __name__=='__main__':main()
