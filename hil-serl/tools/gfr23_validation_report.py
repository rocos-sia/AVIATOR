"""Summarize frozen calibration/geometry diagnostics and prior teacher experiment."""
import json
from collections import Counter
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from pathlib import Path

ROOT=Path(__file__).resolve().parents[2]
OUT=ROOT/'outputs/gfr_native_critic_validation_diagnosis_20261128'
B='B_terminal_stratified';A='A_uniform'

def row_error(r,arm=B):
    return float(np.abs(np.asarray(r['predictions'][arm]).min(1)-r['target']).mean())

def group(rows):
    if not rows:return {'n':0}
    return dict(n=len(rows),A_mae=float(np.mean([row_error(r,A) for r in rows])),
        B_mae=float(np.mean([row_error(r) for r in rows])),
        B_abs_error_sum=sum(row_error(r) for r in rows))

def main():
    assert not (OUT/'report.txt').exists()
    v=json.loads((OUT/'values.json').read_text());late=json.loads((OUT/'later_state_probe.json').read_text())
    geo={r['proposal']:r for r in json.loads((OUT/'geometry_detailed.json').read_text())['rows']}
    gl={r['proposal']:r for r in json.loads((OUT/'geometry_later.json').read_text())['rows']}
    errors={};joints={};pairs={};later={}
    for split in ['fit','validation']:
        rr=[r for r in v['rows'] if r['split']==split and r['kind']=='reject']
        for constraint in sorted({geo[r['proposal']]['constraint_group'] for r in rr}):
            errors[split+'/'+constraint]=group([r for r in rr if geo[r['proposal']]['constraint_group']==constraint])
        for joint in ['L2','R2']:
            joints[split+'/'+joint]=group([r for r in rr if any(j['joint']==joint for j in geo[r['proposal']]['joint_violations'])])
        pairs[split]=dict(Counter(geo[r['proposal']]['endpoint_nearest_pair'] for r in rr if 'clearance' in geo[r['proposal']]['constraint_group']))
    for case in sorted({r['case'] for r in late['rows']}):
        rr=[r for r in late['rows'] if r['case']==case]
        later[case]=dict(**group(rr),constraints=dict(Counter(gl[r['proposal']]['constraint_group'] for r in rr)))
    total=sum(row_error(r) for r in v['rows'] if r['split']=='validation' and r['kind']=='reject')
    contributions={inst:sum(row_error(r) for r in v['rows'] if r['split']=='validation' and r['kind']=='reject' and r['case'].startswith(inst))/total for inst in ['train_00','train_02','train_04']}
    ordered=sorted([r for r in v['rows'] if r['split']=='validation' and r['kind']=='reject'],key=row_error,reverse=True)
    examples=[dict(case=r['case'],proposal=r['proposal'],target=r['target'],
        q_min_per_seed=np.asarray(r['predictions'][B]).min(1).tolist(),geometry=geo[r['proposal']]) for r in ordered[:10]]
    old=json.loads((ROOT/'outputs/gfr_teacher_feedback_parallel_100k_gpu_20261128/final_report/analysis.json').read_text())
    result=dict(actor_updates=0,critic_updates=0,geometry_rejections_reproduced=len(geo)+len(gl),
        teacher_actions_directly_reproduced=len(geo)+len(gl),installation_groups=v['groups'],constraint_groups=errors,
        joint_groups=joints,clearance_pairs=pairs,later_groups=late['groups'],later_case_groups=later,
        validation_error_contribution=contributions,coverage=v['coverage'],feature_support=v['feature_support'],
        worst_examples=examples,teacher_comparison=dict(single_seed=old['single_seed'],paired=old['paired'],
        gate=old['predefined_development_gate'],gained=old['gained'],lost=old['lost']),
        scope='Read-only diagnosis. Original Actor/Critic/source hashes unchanged. No new fitting; heldout30 unused.')
    (OUT/'analysis.json').write_text(json.dumps(result,indent=2)+'\n')
    lines=['B组Critic验证误差定位与在线教师闭环复盘','2026-11-28','',
        '执行范围：所有网络冻结，CUDA推理；Actor更新0，Critic更新0。781个保存的拒绝动作及其教师替代动作均用原DirectOnly checker复现。无新训练，无测试集拟合，原30个留出状态未使用。',
        '三个配对采样种子共享一个初始网络；以下MAE为min(Q1,Q2)跨采样种子均值。完整文件包含两个头的结果。',
        '', '一、按安装拆解：名称train_00/02/04来自原始数据集，在本轮Critic中属于验证安装。',
        '安装 | 拒绝n | A拒绝MAE | B拒绝MAE | B拒绝平均Q | 成功n | B成功MAE']
    for inst in ['train_00','train_02','train_04']:
        r=v['groups']['validation/reject/'+inst];s=v['groups']['validation/success/'+inst][B]
        lines.append(f"{inst} | {r[B]['n']} | {r[A]['min']['mae']:.3f} | {r[B]['min']['mae']:.3f} | {r[B]['min']['prediction_mean']:.3f} | {s['n']} | {s['min']['mae']:.3f}")
    lines.extend(['拒绝目标约-10，成功终止目标约+1.006。train_00占验证拒绝总绝对误差的'+f"{100*contributions['train_00']:.1f}%"+'；train_04的成功估值最差。失败高估与成功低估同时存在，不能用统一Q偏移修复。',
        '', '二、按真实约束拆解（类别互斥；单独关节统计可以重叠）','分组 | n | A MAE | B MAE'])
    for k,g in errors.items():lines.append(f"{k} | {g['n']} | {g['A_mae']:.3f} | {g['B_mae']:.3f}")
    lines.extend(['未观察到速度超限或接触导致的拒绝。净空失败主要为左右link4–墙面；训练和验证均见过这些碰撞对，因此并非全部来自新约束类型。',
        '左臂第2关节上限：训练10例，验证71例；右臂第2关节上限：训练39例，验证65例。验证中有同时触及两关节的动作。',
        '', '三、额外的未见状态诊断：20k–40k旧日志，未被当前Critic使用过。','分组 | n | A MAE | B MAE'])
    for k in ['seen_installation','unseen_installation']:
        r=late['groups'][k];lines.append(f"{k} | {r[B]['n']} | {r[A]['min']['mae']:.3f} | {r[B]['min']['mae']:.3f}")
    for k,g in later.items():lines.append(f"{k} | {g['n']} | {g['A_mae']:.3f} | {g['B_mae']:.3f} | {g['constraints']}")
    lines.extend(['同安装的新状态也失败，排除了“剩余问题仅由换安装引起”的解释。但后期采集Actor和访问轨迹也变化，因此不能把两个安装分组的误差差直接解释成纯安装因果效应。',
        '训练失败只覆盖01/traj0、03/traj1、05/traj1。后期03/traj0和05/traj0虽有原先成功示范，却没有参与拟合的失败边界点；01/traj0的新失败也估错。因此不只是新轨迹标签问题。',
        '', '四、为什么训练点能学准、验证不行：证据与边界',
        '已证实：提高终止采样/有效损失权重能将训练成功及失败MAE都降到约0.16；无须修改网络就能拟合已知点。',
        '已证实：这些拟合未转化为未见状态-动作组合的可靠校准，同安装后期拒绝MAE约6.51。重采样不能增加149个拒绝和9个成功终止点的覆盖。',
        '已观察：验证输入的安装特征至少一个维度超出3个训练安装的逐维范围；部分关节/基底特征也超出训练范围。它支持覆盖局限，不构成模型不可泛化的证明。',
        '限制：验证拒绝到训练拒绝的输入距离与误差Spearman约-0.026，不能简单断言“距离越远误差越大”。几何编码距离不是失败边界距离。',
        '结构性解释（待因果验证）：原始128维输入含当前几何、最小净空、关节裕量、零空间基和参考预览，但没有候选动作执行后的逐约束验收量。Critic需要自己从状态和动作学出有限步非线性约束边界；立即失败处的终止规则使目标产生剧烈变化。稀疏点拟合尚未形成这一规律。',
        '输入范围：相对轮/基座/抓握编码没有显式墙面相对位姿或每个碰撞对的方向信息；当前每安装有不同输入，不是已经证明的相同输入矛盾标签。不能因此直接认定信息缺失是唯一根因。',
        '先前数据审计及本次复现支持排除已检查的终止mask、奖励重建、教师动作错记、接管反馈污染；不等于证明所有软件和所有奖励设计都无问题。',
        '尚未确定：有限数据覆盖、网络表示/输入条件化、共享TD梯度干扰分别承担多少。不能把问题归因于HIL-SERL网络架构本身，更不能认定Actor已能被正确Q修好。',
        '', '五、在线解析教师担当人类干预角色，有没有优势？',
        '角色上可行：学生提议失败后，教师离线/训练时搜索动作，并通过原DirectOnly规则重验后执行；错误学生动作单独记录-10终止分支，正确教师动作记录真实动作与后继。它能提供同状态下可执行/拒绝的对照，并继续访问失败后的任务区域。',
        '当前100k动态教师：3419次干预均找到可直接执行的替代动作；56条教师辅助完成，不能计为学生独立成功。92,117次教师候选检查、约1128秒搜索耗时属于训练数据获取成本，不是部署节省。',
        '独立评测20k：固定示范2/18，动态教师5/18，有早期收益；100k：两组均3/18。开发集固定0/8、动态2/8，但训练集3/10降到1/10，存在新增3例/丢失3例。没有持续总体优势。',
        '这轮100k是旧PyTorch适配配置、gamma=.999，单种子，不是此次原版JAX Critic/gamma=.97的教师对照。不得用它宣称原版HIL-SERL无效或新Critic已证实有效。',
        '教师没有自动修复学习：现有更新没有显式BC项；示范/教师动作先进入回放，Actor主要通过Critic梯度吸收。高质量教师转移若被错误Q泛化和更新方向削弱，不会自动成为学生能力。新失败分支也使终止样本比例和访问分布发生变化。',
        '结论：已证明纠错和持续采集数据的作用，并有早期能力收益信号；尚未证明稳定提升独立完成率或降低部署时延。应保留教师作训练数据来源，不能把教师辅助表现替代学生表现。',
        '', '六、后续边界',
        '此次停止在诊断；不增加步数，不更新Actor，不根据本次验证结果挑checkpoint。建议下一受控实验优先区分固定数据重复曝光与训练划分内新增约束边界覆盖，保持更新预算和B采样相同。按安装×轨迹×L2/R2限位×左右净空覆盖采集，并保留原验证和30个留出状态。',
        '若研究输入/解析边界监督，应另设同数据对照；不能同时增加数据、换输入、改奖励后再归因。终止校准合格后仍需一致策略回报排序及真实Actor受控更新。',
        '', '原始数据：values.json、geometry_detailed.json、later_state_probe.json、geometry_later.json；汇总analysis.json；图diagnosis.png。'])
    (OUT/'report.txt').write_text('\n'.join(lines)+'\n')
    fig,axes=plt.subplots(1,3,figsize=(15,4.7))
    labels=['00','02','04'];xx=np.arange(3)
    for arm,offset,color,label in [(A,-.18,'#4277a8','A: uniform'),(B,.18,'#d17a23','B: terminal-balanced')]:
        yy=[v['groups']['validation/reject/train_'+i][arm]['min']['mae'] for i in labels]
        axes[0].bar(xx+offset,yy,.36,color=color,label=label)
    axes[0].set_xticks(xx,['install '+i for i in labels]);axes[0].set_title('Held-out installation: reject MAE');axes[0].legend(fontsize=8)
    for kind,offset,color in [('reject',-.18,'#d17a23'),('success',.18,'#548b68')]:
        yy=[v['groups']['validation/'+kind+'/train_'+i][B]['min']['mae'] for i in labels]
        axes[1].bar(xx+offset,yy,.36,color=color,label=kind)
    axes[1].set_xticks(xx,['install '+i for i in labels]);axes[1].set_title('B: both terminal classes remain inaccurate');axes[1].legend(fontsize=8)
    yy=[v['groups']['fit/reject/ALL'][B]['min']['mae'],v['groups']['validation/reject/ALL'][B]['min']['mae'],
        late['groups']['seen_installation'][B]['min']['mae'],late['groups']['unseen_installation'][B]['min']['mae']]
    axes[2].bar(range(4),yy,color=['#548b68','#d17a23','#bd5955','#8b6699'])
    axes[2].set_xticks(range(4),['fit\n149','validation\n264','later/seen\n233','later/unseen\n135'],fontsize=8)
    axes[2].set_title('B: unseen states fail even at seen installs')
    for ax in axes:
        ax.set_ylabel('Terminal Q MAE (lower is better)');ax.set_ylim(0,8);ax.grid(axis='y',alpha=.2);ax.set_axisbelow(True)
    fig.suptitle('Frozen Critic diagnosis — 3 sampling continuations; no Actor or Critic updates',fontsize=12)
    fig.tight_layout();fig.savefig(OUT/'diagnosis.png',dpi=160);plt.close(fig)
    print('report generated',OUT,flush=True)

if __name__=='__main__':main()
