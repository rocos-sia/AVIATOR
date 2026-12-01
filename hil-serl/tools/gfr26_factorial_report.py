"""Fixed-endpoint factorial report, no checkpoint selection or learning."""
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT=Path(__file__).resolve().parents[2]
OUT=ROOT/'outputs/gfr_critic_success_factorial_20261128'
ARMS=['old_data','boundary_augmented','S_only','S_R','S_N','S_R_N']
LABELS=['Old data','Original R+N','S only','S+R','S+N','S+R+N']
METRICS={
    'fit_success':('original','fit_success'),
    'fit_reject':('original','fit_reject'),
    'success_coverage':('extra','success_coverage'),
    'boundary_success4':('extra','boundary_success4'),
    'validation_success':('original','validation_success'),
    'validation_reject':('original','validation_reject'),
    'later_success_seen':('extra','later_success_seen'),
    'later_success_unseen':('extra','later_success_unseen'),
    'later_reject_seen':('extra','later_reject_seen'),
    'later_reject_unseen':('extra','later_reject_unseen'),
    'regression_reject':('original','regression_reject')}

def main():
    result=json.loads((OUT/'result.json').read_text());assert result['completed'] and result['actor_updates']==0
    data=json.loads((OUT/'data_report.json').read_text())
    runs=result['results'];final={(r['arm'],r['seed']):r['evaluations'][-1] for r in runs}
    assert all(v['updates']==20000 for v in final.values())
    summary={};means={}
    for arm in ARMS:
        summary[arm]={}
        for metric,(section,key) in METRICS.items():
            vals=[final[arm,s][section][key] for s in [2111,2112,2113]]
            summary[arm][metric]=dict(n=vals[0]['n'],heads={h:{k:float(np.mean([v[h][k] for v in vals])) for k in ['mae','p95_abs','prediction_mean','target_mean']} for h in ['q1','q2','min']},
                seed_min_mae=[v['min']['mae'] for v in vals])
        summary[arm]['full_gate_passes']=sum(final[arm,s]['terminal_gate']['passed'] for s in [2111,2112,2113])
        summary[arm]['exact_terminal_margin']=float(np.mean([x['min'] for s in [2111,2112,2113] for x in final[arm,s]['exact_terminal_pair_margins']]))
        means[arm]={k:v['heads']['min']['mae'] for k,v in summary[arm].items() if isinstance(v,dict) and 'heads' in v}
    effects={}
    comparisons={'success_fix_at_RN':('S_R_N','boundary_augmented'),'success_only':('S_only','old_data'),
        'reject_addition_given_S':('S_R','S_only'),'nonterminal_addition_given_S':('S_N','S_only'),
        'nonterminal_addition_given_SR':('S_R_N','S_R'),'reject_addition_given_SN':('S_R_N','S_N')}
    for name,(a,b) in comparisons.items():
        effects[name]={}
        for metric,(section,key) in METRICS.items():
            delta=[final[a,s][section][key]['min']['mae']-final[b,s][section][key]['min']['mae'] for s in [2111,2112,2113]]
            effects[name][metric]=dict(mean_delta=float(np.mean(delta)),paired_deltas=delta,improved_seeds=sum(d<0 for d in delta))
    interaction={metric:means['S_R_N'][metric]-means['S_R'][metric]-means['S_N'][metric]+means['S_only'][metric] for metric in METRICS}
    # Verify actual accumulated success exposures, same across all factorial arms.
    exposure=[]
    for seed in [2111,2112,2113]:
        cs=[dict(np.load(OUT/f'seed_{seed}'/a/'sample_counts.npz')) for a in ARMS[2:]]
        assert all(np.array_equal(cs[0]['success'],c['success']) for c in cs)
        assert all(c['success'].sum()==160000 for c in cs)
        assert cs[1]['reject'].sum()==cs[3]['reject'].sum()==320000
        assert cs[2]['nonterminal'].sum()==cs[3]['nonterminal'].sum()==160000
        assert np.array_equal(cs[1]['reject'],cs[3]['reject'])
        assert np.array_equal(cs[2]['nonterminal'],cs[3]['nonterminal'])
        exposure.append(dict(seed=seed,new_success_draws=int(cs[0]['success'].sum()),new_success_visited=int(np.sum(cs[0]['success']>0)),
            old_success_draws=480000,total_success_draws=640000,matched_across_arms=True))
    # Later probe per-installation errors, weighted by number of transitions.
    installations={}
    for arm in ARMS:
        installations[arm]={}
        for kind in ['later_success','later_reject']:
            per={}
            for seed in [2111,2112,2113]:
                v=final[arm,seed]['extra'][kind+'_per_case']
                for case,stats in v.items():
                    inst=case.split('/')[0];per.setdefault(inst,[]).append((stats['n'],stats['min']['mae']))
            installations[arm][kind]={inst:float(sum(n*x for n,x in vals)/sum(n for n,x in vals)) for inst,vals in per.items()}
    analysis=dict(summary=summary,paired_effects=effects,factorial_interaction_mae=interaction,
        success_exposures=exposure,later_installation_mae=installations,actor_updates=0,
        source_hashes_unchanged=result['source_hashes_unchanged'],actor_training_unlocked=False,
        limits='3 paired sampling continuations, not3 independent initializations. Fixed final20000 endpoint.12 old validation success and12 later successes only. Multiple actions per terminal state. No policy evaluation, no Actor updates. Existing qualification validation reused for development; original30 heldout untouched.')
    boundary=json.loads((OUT/'boundary_pairs.json').read_text()) if (OUT/'boundary_pairs.json').exists() else None
    if boundary:
        analysis['boundary_pair_points']={}
        for a in ARMS:
            analysis['boundary_pair_points'][a]={}
            for i in [382,383,384,385,402,403,404,405]:
                pts=[next(p for p in r['points'] if p['index']==i) for r in boundary['rows'] if r['arm']==a]
                analysis['boundary_pair_points'][a][str(i)]=dict(q_min_mean=float(np.mean([p['q_min'] for p in pts])),
                    target=pts[0]['target'],replacement_draws=[p['augmentation_draws'] for p in pts])
    (OUT/'analysis.json').write_text(json.dumps(analysis,indent=2)+'\n')
    lines=['AVIATOR GFR26：成功覆盖修复与拒绝/非终止采样的 2×2 受控对照',
        '2026-11-28；本轮 Actor/温度更新均为 0，原版 Critic 在 CUDA 上训练。',
        '', '结论',
        f"成功覆盖修复有效：只补S相对旧数据，验证成功MAE {means['old_data']['validation_success']:.3f}→{means['S_only']['validation_success']:.3f}；在R+N条件下补S，{means['boundary_augmented']['validation_success']:.3f}→{means['S_R_N']['validation_success']:.3f}。两项改善均三个配对种子一致。",
        f"但成功与拒绝仍未同时学准：四组完整原资格门槛均0/3。在S基础上加R，成功MAE增加{effects['reject_addition_given_S']['validation_success']['mean_delta']:.3f}；加N增加{effects['nonterminal_addition_given_S']['validation_success']['mean_delta']:.3f}，各自三个种子一致。当前固定干预下R的损害更大，不能主要归因于新增非终止自举。",
        '这是配对采样干预的结果，不是对所有Critic/数据集的普遍结论。N在已有R时对成功MAE的平均效应略有缓解，且种子不一致，表明存在交互；不能简单将两类损害相加。Actor继续冻结，不启动策略训练、不增加网络或更新预算。',
        '', '固定实验条件',
        '每个种子从相同 B10000 checkpoint（含 Adam、目标网络、JAX RNG）开始，再训练10000次，最终20000。四组×三个配对采样种子；旧数据/原补边界两个参照复用已完成的同起点、同预算checkpoint，并在新增探针上只读评估。',
        'S=成功覆盖修复；R=新增拒绝；N=新增非终止。S_only/S_R/S_N/S_R_N。每批仍64拒绝、64成功、128非终止。S替换16个在线成功槽位，不增加成功总比例；R替换32个拒绝槽位；N替换16个非终止槽位。其余样本、行排列、策略随机噪声配对；Actor冻结且仍为原版资格验证的随机初始化策略。',
        f"成功池：{data['success_transitions']}条转移、{data['unique_states']}个不同状态、6条训练轨迹、3个训练安装；相对旧fit新增{data['new_to_old_fit']}个(s,a)。原未采样4条全部纳入。201次原始DirectOnly验收用于终点动作补充；在线replay成功保留原真实标签。按case→state→action采样，避免单一状态网格点过多。",
        '只使用0–40k训练安装数据与既有训练安装示范；验证安装不采样。40–60k额外12成功终止转移仅作评测（8已见安装新状态、4跨安装）；原582/378个后续拒绝探针保留。通过精确状态及(s,a)重合检查；原30留出状态未使用。',
        '每种子每组成功采样640000次：480000旧成功+160000覆盖池，四组覆盖池逐样本次数完全相同。R/N共享的逐样本计数也相同。',
        '', '固定最终20000时的 min(Q1,Q2) MAE（三种子均值，越小越好）',
        'metric | '+' | '.join(ARMS)]
    for metric in METRICS:lines.append(metric+' | '+' | '.join(f'{means[a][metric]:.4f}' for a in ARMS))
    lines.append('full_gate_passes | '+' | '.join(f"{summary[a]['full_gate_passes']}/3" for a in ARMS))
    lines += ['', '同状态成功终止/拒绝终止的精确目标差诊断',
        '仅使用原两个边界终点，成功与拒绝均终止，真实目标差约11.006；属于训练状态诊断，不能视为留出泛化。']
    for a in ARMS:lines.append(f"{a}: mean min-Q margin={summary[a]['exact_terminal_margin']:.5f}")
    if boundary:
        lines += ['两个最接近边界的成功/拒绝动作对（成功与拒绝都是精确终止，不涉及bootstrap）：']
        for i,j in [(383,384),(403,404)]:
            pos=analysis['boundary_pair_points']['S_R_N'][str(i)];neg=analysis['boundary_pair_points']['S_R_N'][str(j)]
            lines.append(f"  pair {i}/{j}: true {pos['target']:.4f}/{neg['target']:.4f}; S_R_N Q {pos['q_min_mean']:.4f}/{neg['q_min_mean']:.4f}; replacement counts {pos['replacement_draws']}/{neg['replacement_draws']}; action L2={boundary['local_boundary_action_distances'][f'{i}_{j}']:.6f}")
        lines += ['这两条正样本已被多次采样，仍被压成负值；不能再解释成零曝光。只补S时正例约+1，但紧邻拒绝动作也约+1；加入R后能区分较远动作，却尚未学准紧邻边界的约11分目标跳变。',
            '成功池整体训练MAE约0.28仍会掩盖这类关键正例的巨大误差。两个近边界正例在覆盖池中的曝光约为邻近新拒绝样本的1/3；这提示需要单独考察边界对的局部权重，但本轮没有验证平衡它们是否足够。不能据此宣布网络容量不足或必须增加几何输入。']
    lines += ['', '配对变化：负数为误差改善；不按验证结果挑选checkpoint']
    for name,d in effects.items():
        lines.append(name)
        for k in ['validation_success','validation_reject','later_success_seen','later_success_unseen','later_reject_seen','later_reject_unseen','regression_reject']:
            v=d[k];lines.append(f"  {k}: delta={v['mean_delta']:+.4f}; improved {v['improved_seeds']}/3; paired={','.join(f'{x:+.4f}' for x in v['paired_deltas'])}")
    lines += ['', '交互作用：MAE(SRN)-MAE(SR)-MAE(SN)+MAE(S)；正数表示组合误差高于简单加和预期']
    for k,v in interaction.items():lines.append(f'{k}: {v:+.5f}')
    lines += ['', '成功估值方向（目标约+1.006，三种子均值）']
    for a in ARMS:
        lines.append(a+': '+', '.join(f"{k} Q={summary[a][k]['heads']['min']['prediction_mean']:.4f}" for k in ['success_coverage','validation_success','later_success_seen','later_success_unseen']))
    lines += ['', '后续时段逐安装 MAE（各安装内样本加权，三个种子均值）']
    for a,by in installations.items():
        lines.append(a)
        for kind,v in by.items():lines.append('  '+kind+': '+', '.join(f'{k}={x:.4f}' for k,x in sorted(v.items())))
    lines += ['', '门槛与解释边界',
        '原资格门槛未改变：验证成功MAE<=0.25；验证拒绝/原退化轨迹拒绝MAE<=1且P95<=2；Q1/Q2/min均须满足。后续新增探针另报告，不以新数据训练误差代替泛化。',
        '本次只改变采样支持及类内分配，不能将效应解释成纯网络结构因果；新增成功覆盖同时改变了正样本动作范围和状态范围。R/N分离能定位相同成功覆盖下的采样干预效应，仍不能将所有N效应等同于纯自举误差。',
        '非终止TD误差使用各自移动目标，只是自洽性，不是可信长期回报误差。新成功有多动作共用状态；12条原验证成功、12条后续成功样本很少，不足以确认广泛跨安装可靠性。',
        '三个种子是同原生网络初始化的配对采样续训，未对独立网络初始化推广。原30独立测试状态不用于当前方法选择。',
        '没有增加Actor训练；本实验不能证明策略成功率改善。所有冻结部分及源文件哈希已核验。']
    (OUT/'report.txt').write_text('\n'.join(lines)+'\n')
    fig,axs=plt.subplots(2,2,figsize=(13,8),layout='constrained')
    colors=['#777777','#b6a49b','#397abd','#39a88d','#d9a329','#ce5a66']
    for ax,metric,title in zip(axs.flat,['validation_success','validation_reject','later_success_seen','later_reject_seen'],
        ['Validation success terminals (12)','Validation rejected actions (264)','Later seen-install successes (8)','Later seen-install rejects (582)']):
        for a,col,label in zip(ARMS,colors,LABELS):
            rr=[r for r in runs if r['arm']==a];section,key=METRICS[metric]
            vals=np.array([[e[section][key]['min']['mae'] for e in r['evaluations']] for r in rr])
            x=np.array([10000,12500,15000,20000])/1000
            ax.plot(x,vals.mean(0),'o-',label=label,color=col,lw=1.4,ms=3)
            ax.fill_between(x,vals.min(0),vals.max(0),color=col,alpha=.07)
        ax.set(title=title,xlabel='Total Critic updates (k)',ylabel='min-Q MAE')
        ax.axhline(.25 if 'success' in metric else 1,color='black',ls=':',lw=.8)
    axs[0,0].legend(fontsize=8,ncol=2)
    fig.suptitle('GFR26 | Frozen Actor | Matched 10k-update budget | Shade: 3 sampling seeds (not CI)')
    fig.savefig(OUT/'comparison.png',dpi=160);plt.close(fig)
    print(json.dumps(dict(means=means,gate={a:summary[a]['full_gate_passes'] for a in ARMS}),indent=2))

if __name__=='__main__':main()
