"""Final paired100k report from saved results; no evaluation or training changes."""
import base64
from collections import Counter
import hashlib
import html
import json
from pathlib import Path
from datetime import datetime
from zoneinfo import ZoneInfo
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT=Path(__file__).resolve().parents[2]
PAR=ROOT/'outputs/gfr_teacher_feedback_parallel_100k_gpu_20261128'
FIX=ROOT/'outputs/gfr_teacher_feedback_scratch_100k_gpu_20261127/seed_11/fixed_demo'
TEACH=PAR/'teacher_run/seed_11/dynamic_teacher'
AUDIT=ROOT/'outputs/gfr_feedback_integrity_audit_20261128'


def read(p):return json.loads(p.read_text())


def table(headers,rows):
    return '<table><thead><tr>'+''.join('<th>'+html.escape(str(v))+'</th>' for v in headers)+'</tr></thead><tbody>'+''.join('<tr>'+''.join('<td>'+html.escape(str(v))+'</td>' for v in row)+'</tr>' for row in rows)+'</tbody></table>'


def main():
    results={label:read(path/'result.json') for label,path in [('固定示范',FIX),('动态教师',TEACH)]}
    assert all(r['execution_completed'] and r['proposals']==100000 for r in results.values())
    paired=read(PAR/'paired_evaluations.json')
    assert [r['proposals'] for r in paired]==[0,20000,40000,60000,80000,100000]
    audits=read(AUDIT/'report.json');probe=read(AUDIT/'fixed_probe.json')
    assert any(r['arm']=='dynamic_teacher' and r['step']==100000 for r in audits['results'])
    out=PAR/'final_report';out.mkdir(exist_ok=True)
    protocol=read(FIX.parents[1]/'protocol.json')
    hashes={p:hashlib.sha256(Path(p).read_bytes()).hexdigest() for p in protocol['sources']}
    assert hashes==protocol['sources']
    rows=[]
    for r in paired:
        s=r['splits'];a=sum(v['fixed_completed'] for v in s.values());b=sum(v['teacher_completed'] for v in s.values())
        rows.append([r['proposals'],f'{a}/18',f'{b}/18',f"{s['train']['fixed_completed']}/10",f"{s['train']['teacher_completed']}/10",
                     f"{s['development']['fixed_completed']}/8",f"{s['development']['teacher_completed']}/8",
                     f"{s['development']['fixed_mean_progress']:.1%}",f"{s['development']['teacher_mean_progress']:.1%}"])
    window=[]
    for label,path in [('固定示范',FIX),('动态教师',TEACH)]:
        old={'proposal_rejections':0,'interventions':0,'assisted_training_completions':0,'unassisted_training_completions':0}
        for line in (path/'learning.jsonl').open():
            r=json.loads(line)
            if r['proposals']%20000:continue
            window.append(dict(arm=label,end=r['proposals'],rejected=r['proposal_rejections']-old['proposal_rejections'],
                intervention_rate=(r['interventions']-old['interventions'])/20000,
                assisted_completions=r['assisted_training_completions']-old['assisted_training_completions'],
                unassisted_completions=r['unassisted_training_completions']-old['unassisted_training_completions']))
            old=r
    final=paired[-1]
    gate=bool(final['gained']) and not final['lost']
    reasons={}
    for label,path in [('固定示范',FIX),('动态教师',TEACH)]:
        ev=read(path/'evaluations.json')[-1]
        reasons[label]=dict(Counter(r['termination'] for r in ev['rows']))
    machine=dict(created_at=datetime.now(ZoneInfo('Asia/Shanghai')).isoformat(),single_seed=11,
        paired=paired,training_results=results,window_statistics=window,final_termination_counts=reasons,
        predefined_development_gate=gate,gained=final['gained'],lost=final['lost'],
        source_hashes_verified=True,heldout30_used=False,heldout_installations_evaluated=False,
        interpretation='Descriptive single-seed comparison of adapted algorithm, not a reproduction of native HIL-SERL. Teacher acquisition costs differ. No exclusive deployment latency measurement.')
    (out/'analysis.json').write_text(json.dumps(machine,ensure_ascii=False,indent=2)+'\n')
    fig,ax=plt.subplots(1,3,figsize=(15,4.3),layout='constrained')
    x=[r['proposals']/1000 for r in paired]
    for key,label,color in [('fixed','Fixed demos','#386cb0'),('teacher','Dynamic teacher','#e07029')]:
        y=[sum(s[key+'_completed'] for s in r['splits'].values()) for r in paired]
        ax[0].plot(x,y,'o-',label=label,color=color)
        arm='fixed_demo' if key=='fixed' else 'dynamic_teacher'
        ps=probe[arm]
        ax[1].plot([r['step']/1000 for r in ps],[r['fixed_20k_probe']['reject']['mae'] for r in ps],'o-',label=label,color=color)
        ws=[r for r in window if r['arm']==('固定示范' if key=='fixed' else '动态教师')]
        ax[2].plot([r['end']/1000 for r in ws],[100*r['rejected']/20000 for r in ws],'o-',label=label,color=color)
    titles=['Independent completion (18 cases)','Error on each arm\'s fixed20k failures','Proposal rejection per20k window (%)']
    for a,title in zip(ax,titles):
        a.set_title(title,fontsize=10);a.set_xlabel('Student proposals (thousands)');a.grid(alpha=.25)
    ax[0].set_ylim(0,18);ax[0].legend(fontsize=8);fig.savefig(out/'paired100k.png',dpi=160);plt.close(fig)
    image=base64.b64encode((out/'paired100k.png').read_bytes()).decode()
    qrows=[]
    for r in audits['results']:
        if r['arm']!='dynamic_teacher':continue
        g=r['values']['groups'];p=next(p for p in probe['dynamic_teacher'] if p['step']==r['step'])
        qrows.append([r['step'],f"{g['online_nonterminal']['q']['mean']:.2f}",f"{g['online_nonterminal']['target']['mean']:.2f}",
            f"{g['online_reject']['q']['mean']:.2f}",f"{p['fixed_20k_probe']['reject']['prediction']['mean']:.2f}",
            f"{p['fixed_20k_probe']['reject']['mae']:.2f}"])
    totals=[[label,r['proposal_rejections'],r['interventions'],r['teacher_candidate_checks'],f"{r['teacher_seconds']:.1f}",r['assisted_training_completions'],r['unassisted_training_completions']] for label,r in results.items()]
    s=final['splits'];fc=sum(v['fixed_completed'] for v in s.values());tc=sum(v['teacher_completed'] for v in s.values())
    conclusion=f'最终100k：固定示范 {fc}/18，动态教师 {tc}/18。预设开发门槛（新增至少1个完成案例且没有丢失案例）'+('通过' if gate else '未通过')+'。'
    document='''<!doctype html><html lang="zh-CN"><meta charset="utf-8"><title>AVIATOR 配对100k实验报告</title><style>
    body{font:16px/1.65 system-ui,sans-serif;color:#202c3a;max-width:1180px;margin:40px auto;padding:0 24px}h1{font-size:28px}h2{font-size:21px;margin-top:32px}table{border-collapse:collapse;width:100%;font-size:14px}th,td{border:1px solid #ccd5df;padding:8px;text-align:left}th{background:#edf2f7}img{width:100%}.note{background:#edf2f7;padding:16px;border-left:4px solid #386cb0}a{color:#245b94}</style><body>'''
    document+='<h1>AVIATOR：固定示范与动态教师反馈的配对100k结果</h1><p>'+html.escape(machine['created_at'])+'</p><p class="note">'+conclusion+'</p>'
    document+='<p>两组均从零初始化，seed11，100,000次学生提议，每20k冻结评测。10个训练案例和8个开发案例均以单次确定性Actor、原DirectOnly checker、拒绝即终止运行完整轨迹。教师辅助完成不计为独立成功。30个保留状态及正式跨安装留出测试未使用。</p>'
    document+='<img alt="配对完成率、固定失败样本价值误差、提议拒绝率" src="data:image/png;base64,'+image+'">'
    document+='<h2>1. 各节点独立评测</h2>'+table(['提议数','固定总完成','教师总完成','固定训练','教师训练','固定开发','教师开发','固定开发平均进度','教师开发平均进度'],rows)
    document+='<p>最终逐案例新增完成：'+html.escape(str(final['gained']))+'；丢失完成：'+html.escape(str(final['lost']))+'。这是同案例配对结果；不能把单个种子的差异当作统计显著或跨安装泛化结论。</p>'
    document+='<h2>2. 训练中教师介入和数据成本</h2>'+table(['组别','学生拒绝','教师替换','教师候选验算','教师计算秒数','辅助完成回合','无接管完成回合'],totals)
    document+=table(['组别','窗口终点','学生拒绝数','介入率','辅助完成','无接管完成'],[[r['arm'],r['end'],r['rejected'],f"{r['intervention_rate']:.2%}",r['assisted_completions'],r['unassisted_completions']] for r in window])
    document+='<p>训练回合使用随机策略且两组访问状态分布不同，不能将上述回合计数直接当作配对独立成功率。两组学生提议数和梯度更新预算相同，动态教师有额外几何计算和数据行，采集成本并不相同。并发运行耗时不能作为独占端到端时延证据。</p>'
    document+='<h2>3. Critic失准：固定样本仍持续恶化</h2>'+table(['动态教师步数','非终止Q均值','非终止TD目标','当前拒绝池Q均值','固定20k拒绝样本Q','固定样本MAE'],qrows)
    document+='<p>Q均使用双Q的最小值。非终止统计每类抽样至多4096条；固定探针使用20k已有的同一批413个教师组拒绝样本。其正确目标始终约−10。固定示范曲线使用该组自己的109个20k拒绝样本，两条误差曲线不代表跨组完全相同的测试点。</p>'
    document+='<p>当前每步奖励为10Δ进度−0.0001−0.0001‖动作变化‖²，成功另加1、拒绝另减10。剩余奖励回报上限为10(1−进度)+1，起点不超过11。数百量级Q已经违反此奖励上限。奖励重算、终止掩码、自动重置后继、教师实际动作与拒绝分支审计未发现错配；这不等于已排除所有实现错误。</p>'
    document+='<h2>4. 本轮能得出的结论</h2><ul><li>动态教师20k曾提高开发/训练独立完成，但应结合最终配对结果判断收益是否保持，不能只报告最好checkpoint。</li><li>动态教师数据没有自动解决价值学习失准；固定失败样本的误差扩大，不能仅归因于新样本更难。</li><li>自举目标同步升高、双Q共同乐观，以及终止与非终止梯度干扰支持价值误差累积的解释，但没有单因素因果对照。</li><li>本轮是PyTorch适配：ReLU、γ=0.999；不是官方JAX/Tanh、默认γ=0.97的直接复现。不能据此宣布官方HIL-SERL失败。</li><li>5ms只是积分参考，未作为部署截止时间；本报告不以MuJoCo跟踪误差作为成功门槛。</li></ul>'
    document+='<h2>5. 原版Critic资格预检（独立实验）</h2><p>独立JAX环境已直接导入固定官方提交c32939bccb65f3b8c43a9f9add3d322d4ab0264a的Critic/MLP/SAC，只接入128维状态和2维动作；官方源码未修改。Tanh、LayerNorm、γ=0.97，Actor与温度冻结。</p>'
    native=ROOT/'outputs/gfr_native_hilserl_critic_qualification_20261128/result.json'
    if native.exists():
        nd=read(native)
        document+='<p>固定3000次Critic-only预检已完成，终止门槛'+('通过' if nd['terminal_gate']['passed'] else '未通过')+'；Actor更新次数为'+str(nd['actor_updates'])+'。只有终止估值与同状态完整回报排序均通过才允许Actor更新。</p>'
        document+=table(['验证类别','min-Q平均估值','真实目标均值','MAE','通过'],[[r['group'],f"{r['prediction_mean']:.3f}",f"{r['target_mean']:.3f}",f"{r['mae']:.3f}",r['passed']] for r in nd['terminal_gate']['checks'] if r.get('head')=='min'])
        document+='<p>本次终止门槛失败后停止，未执行后续完整回报排序、未启动Actor训练。此预检预算与Actor冻结条件不同于旧100k交互实验，不能据此断言原版方法无效，也不能把数值规模变化归功于某一个配置。完整记录在 outputs/gfr_native_hilserl_critic_qualification_20261128/qualification_report.txt。</p>'
    document+='<h2>数据与可复查性</h2><p>本目录 analysis.json 含逐案例配对、窗口统计和最终计数；原始证据在相邻paired_evaluations.json及两组checkpoint/evaluations.json。价值审计位于 outputs/gfr_feedback_integrity_audit_20261128/report.json 和 fixed_probe.json。原实验源文件和示范数据哈希全部匹配冻结协议。</p></body></html>'
    (out/'report.html').write_text(document)
    (out/'summary.txt').write_text(conclusion+'\n'+json.dumps(dict(gained=final['gained'],lost=final['lost'],rows=rows),ensure_ascii=False,indent=2)+'\n')
    print(conclusion,flush=True)


if __name__=='__main__':main()
