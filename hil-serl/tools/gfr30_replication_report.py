"""Summarize paired outcomes and first measurable differences on shared trace prefixes."""
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

out = Path(__file__).resolve().parents[2]/'outputs/gfr30_train02_replication'
def read(p):
    return json.loads(p.read_text())

def first(x,threshold,start=0):
    hits=np.flatnonzero(x[start:]>threshold)
    return None if len(hits)==0 else int(hits[0])+start+1

def reasons(row):
    if row[8]:
        return []
    flags=[row[4]<-1e-9,row[5]<-1e-9,row[6]<-2e-5,bool(row[9])]
    result=[s for s,v in zip(['joint','clearance','speed','contact'],flags) if v]
    assert result
    return result

def main():
    assert read(out/'status.json')['completed']
    spec=read(out/'protocol.json')
    offsets=spec['offsets']
    th=spec['thresholds']
    fig,axs=plt.subplots(len(offsets),3,figsize=(13,9),layout='constrained')
    summary=[]
    for ix,offset in enumerate(offsets):
        base=out/f'minus_{offset:02}'
        anchor=read(base/'anchor.json')
        pairs=[]
        for seed in spec['seeds']:
            a,b=[np.load(base/f'{k}_{seed}.npz')['trace'] for k in 'AB']
            ra,rb=[read(base/f'{k}_{seed}.json') for k in 'AB']
            for run,trace in ((ra,a),(rb,b)):
                assert len(trace)==run['accepted']+(not run['completed'])
            n=min(len(a),len(b))
            delta=b[:n]-a[:n]
            ad=np.linalg.norm(delta[:,:2],axis=1)
            md=np.linalg.norm(delta[:,2:4],axis=1)
            divergence=dict(proposal=first(ad,th['proposal_l2'],1),mean=first(md,th['mean_l2'],1),
                            joint=first(abs(delta[:,4]),th['joint_rad']),
                            clearance=first(abs(delta[:,5]),th['clearance_m']),
                            speed=first(abs(delta[:,6]),th['speed_rad_s']))
            end=min(n,25)
            axs[ix,0].plot(np.arange(2,end+1),ad[1:end],color='#71439d',alpha=.48)
            axs[ix,2].plot(np.arange(1,end+1),1000*delta[:end,5],color='#256692',alpha=.6)
            for t,color in ((a,'#b24b26'),(b,'#007d7d')):
                length=min(len(t),25)
                axs[ix,1].plot(np.arange(1,length+1),1000*t[:length,5],color=color,alpha=.55)
            pairs.append(dict(seed=seed,A=ra,B=rb,A_reject=reasons(a[-1]),B_reject=reasons(b[-1]),
                              threshold_first_step=divergence,
                              first_q_displacement_rad=float(np.max(abs(delta[0,12:]))),
                              first_end_clearance_gap_mm=float(delta[0,7]*1000),
                              next_actor_delta=float(ad[1]) if n>=2 else None,
                              next_actor_mean_delta=float(md[1]) if n>=2 else None,
                              B_clearance_mm_at_A_rejection=float(b[len(a)-1,5]*1000) if not ra['completed'] and len(b)>=len(a) else None))
        d=np.array([p['B']['soft_return']-p['A']['soft_return'] for p in pairs])
        summary.append(dict(offset=offset,step=anchor['step'],initial_check=anchor['initial_check'],q=anchor['q'],
            completion=[sum(p[k]['completed'] for p in pairs) for k in 'AB'],
            accepted_ranges=[[min(p[k]['accepted'] for p in pairs),max(p[k]['accepted'] for p in pairs)] for k in 'AB'],
            soft_delta_b_minus_a=float(d.mean()),difference_by_seed=d.tolist(),
            per_seed_B_longer=sum(p['B']['accepted']>p['A']['accepted'] for p in pairs),
            plain_delta_b_minus_a=float(np.mean([p['B']['discounted_reward']-p['A']['discounted_reward'] for p in pairs])),
            predicted_min_q_delta=float(np.diff(np.min(anchor['q'],axis=1))[0]),
            descriptive_mc_standard_error=float(d.std(ddof=1)/np.sqrt(len(d))),pairs=pairs))
        axs[ix,0].set_ylabel(f'Offset −{offset}\naction L2')
        axs[ix,2].axhspan(-.01,.01,color='#cccccc',alpha=.4)
        axs[ix,2].set_ylabel('B − A (mm)')
        axs[ix,1].axhline(0,color='0.25',lw=.9);axs[ix,1].set_ylabel('clearance slack (mm)')
    axs[0,0].set_title('Difference in sampled Actor proposals')
    axs[0,1].set_title('Candidate clearance above the 5 mm threshold')
    axs[0,1].plot([],[],color='#b24b26',label='A [1, −1]')
    axs[0,1].plot([],[],color='#007d7d',label='B [1, 0.75]')
    axs[0,1].legend()
    axs[0,2].set_title('Paired clearance difference\n(shaded band ±0.01 mm)')
    for ax in axs.flat:
        ax.set_xlim(.5,25.5);ax.grid(alpha=.16)
    for ax in axs[-1]: ax.set_xlabel('Proposal number (first action forced)')
    fig.savefig(out/'divergence.png',dpi=150)
    (out/'analysis.json').write_text(json.dumps(summary,indent=2,allow_nan=False))
    lines=['train_02，冻结 60k Actor，配对 DirectOnly 回放。第1次提议是指定动作，第2次开始由同一 Actor 接续。每一行6组新噪声。',
           '提前步数 | A/B 完成次数 | 接受步数范围 A/B | B−A 平均软回报 | 两动作 min-Q (A/B)']
    for r in summary:
        lines.append(f"{r['offset']} | {r['completion']} | {r['accepted_ranges']} | {r['soft_delta_b_minus_a']:.4f} | {np.min(r['q'],axis=1).round(4)}")
        for field in r['pairs'][0]['threshold_first_step']:
            steps=[p['threshold_first_step'][field] for p in r['pairs']]
            lines.append(f"  {field}: 首次超过诊断阈值的提议编号 {steps}")
    lines.extend(['按协议逐对记录，通过/拒绝一律保留。几何差值阈值具有度量单位，首次越过阈值不等于物理差异首次产生。',
                  '动作对按上一轮开发结果挑选；同轨迹相邻状态和新随机数仅检验局部复现。用于方法开发后，正式排序测试仍需独立轨迹与安装。'])
    near=summary[0]
    gaps=[p['B_clearance_mm_at_A_rejection'] for p in near['pairs']]
    lines.extend(['', f"原快照：6对中B走得更远 {near['per_seed_B_longer']} 对。A触发拒绝时，配对B的净空余量范围为 {min(gaps):.3f}–{max(gaps):.3f} mm。",
                  '首动作后构型和可见动作历史同时改变。轨迹分化时间能定位现象，不能区分这两个因素的因果作用。',
                  '开发校准关注两类状态：临近拒绝时的明显回报差，以及提前5/10步时的近似等价。小样本的经验均值保留逐种子值和标准误。'])
    (out/'report.txt').write_text('\n'.join(lines)+'\n')

if __name__=='__main__':
    main()
