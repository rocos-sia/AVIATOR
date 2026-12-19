"""Frozen factorial diagnostic: SAC replay sampler x fraction of targeted original-teacher blocks."""
from pathlib import Path

import numpy as np
import torch

from tools import gfr31_demo_source_attribution as attribution
from tools.gfr31_demo_source_attribution import prev, segments, inputs, read, dump, fingerprint, sha

OUT = Path('outputs/gfr32_decoupled_sampling_20261201')
GROUPS = 20
RATIOS = tuple(range(0,101,5))
MODES = attribution.SAMPLERS


def factorial(actor, critics, alpha, data, source, seed, rep):
    idx_path=segments.OUT/f'indices_{seed}_{rep}.npz'
    assert sha(idx_path)==read(attribution.OUT/'complete.json')['inputs'][str(idx_path)]
    with np.load(idx_path) as ids:
        raw={m:attribution.terms(actor,critics,alpha,data,source,ids,m,seed,rep) for m in MODES}
        uniform=ids['original_static'][:,:80]
        targeted=ids['all_segments_static'][:,:80]
    assert uniform.shape==targeted.shape==(64,80)
    assert (source[uniform]==0).all() and (source[targeted]==0).all()
    np.testing.assert_array_equal(np.diff(targeted.reshape(64,GROUPS,4),axis=2),np.ones((64,GROUPS,3),int))
    rng=np.random.default_rng(46487+seed+rep*10000)
    order=np.stack([rng.permutation(GROUPS) for _ in range(64)])
    np.save(OUT/f'block_order_{seed}_{rep}.npy',order)
    sx,sa=data[:2]
    params=tuple(actor.parameters())
    other=raw['all_segments'][:,3:].sum(1)
    sac={m:raw[m][:,:2].sum(1) for m in MODES}
    vectors={}
    for n,pct in enumerate(RATIOS):
        if n in (0,GROUPS):
            teacher=raw[MODES[int(n==GROUPS)]][:,2]
        else:
            mask=np.zeros((64,GROUPS),bool)
            mask[np.arange(64)[:,None],order[:,:n]]=True
            mixed=np.where(np.repeat(mask,4,axis=1),targeted,uniform)
            grads=[]
            for rows in mixed:
                # 80 teacher rows out of 128 demos, with the other 48 rows fixed.
                error=(actor(sx[rows,:128])-sa[rows]).square().mean()
                grads.append(prev.flat_grad(-error*(80/128),params))
            teacher=torch.stack(grads)
        for m in MODES:
            total=sac[m]+other+teacher
            scale=(1./(total.norm(dim=1,keepdim=True)+1e-6)).clamp(max=1.)
            vectors[f'{m}_{pct}']=(total*scale).double().mean(0).float()
    return list(vectors),torch.stack(list(vectors.values()))


def evaluate(job,actor,grads):
    seed,_,rec,_,_=job
    stem=f"s{seed}__{rec['case'].replace('/','__')}"
    prior=read(attribution.OUT/(stem+'.json'))
    env=prev.make_env(rec)
    geo=prev.LocalGeometry(rec['true_model'])
    rows=[]
    try:
        with np.load(prev.REPLAY/(stem+'.npz')) as z:
            states,features,actions,passed=[z[k] for k in ('states','features','actions','passed')]
        for old in prior['rows']:
            i=old['step']-1
            state=states[i]
            obs=prev.unpack_state(env,state)
            np.testing.assert_allclose(obs,features[i,:128],atol=1e-6,rtol=0)
            assert passed[i].all()
            a=actions[i,1]
            ok,base=prev.physics(env,state,geo,a,prior['constraint'])
            assert ok and abs(base-old['base_margin'])<1e-7
            results={}
            for rep,(names,mat) in enumerate(grads):
                res={}
                for key,v in zip(names,prev.projected_grads(actor,obs,mat)):
                    ok,margin=prev.physics(env,state,geo,prev.moved(a,v),prior['constraint'])
                    gain=float(margin-base)
                    res[key]=dict(gain=gain,passed=ok,good=bool(ok and gain>1e-6),vector=v.tolist())
                for key,refkey in [('all_segments_0','resample_teacher'),('all_segments_100','full'),
                                   ('original_100','original_sac')]:
                    ref=old['results'][str(rep)]['all_segments/'+refkey]
                    new=res[key]
                    np.testing.assert_allclose(new['vector'],ref['vector'],atol=2e-5,rtol=4e-4)
                    assert new['good']==ref['good'] and new['passed']==ref['passed'] and abs(new['gain']-ref['gain'])<2e-5
                results[str(rep)]=res
            rows.append(dict(step=i+1,base_margin=base,results=results))
        dump(OUT/(stem+'.json'),dict(seed=seed,case=rec['case'],constraint=prior['constraint'],rows=rows))
        print(stem,flush=True)
    finally:
        env.close()


def counts(case,mode,pct):
    return [sum(row['results'][str(i)][f'{mode}_{pct}']['good'] for row in case['rows']) for i in range(3)]


def report():
    cases=[read(p) for p in sorted(OUT.glob('s*__*.json'))]
    assert [(c['seed'],c['case']) for c in cases]==sorted(attribution.TARGETS)
    assert all(len(c['rows'])==9 for c in cases)
    results=[]
    lines=['# SAC 与原教师模仿解耦抽样的冻结诊断','',
           '每格为固定 9 个状态在三次重抽中的正确数。正确要求合计梯度的等幅动作扰动（0.05，动作裁剪至合法范围）通过独立仿真验收，且较冻结 Actor 原动作的目标余量增加超过 0.000001 mrad 或 mm。两具 Actor 和对应双 Critic 均逐项核对指纹。','',
           'SAC 每批 256 个状态（128 示范、128 学生）来自指定抽样器。模仿每批 128 条，其中原教师 80 条，恢复、减速、在线接管各 16 条。后三类始终使用上一轮的片段索引。比例表示 80 条中按边界规则特意抽取的行数占比，剩余取原抽样，原抽样也可能访问边界。每批按固定随机顺序替换完整 4 步片段，各比例共享其余行，两个 SAC 组使用同一模仿批。原损失系数和逐批裁剪均保留。','',
           '每次重抽沿用上一轮的 64 批索引及相同 SAC 噪声，开发状态只用于评分。每个状态和每次重复的三个可对照端点均复现上轮向量、验收结果和余量变化。原 SAC 配 0% 时，另外三类模仿仍采用片段抽样。','',
           '宽松筛选要求种子 11 三次均 9/9，种子 23 的两条轨迹各自在三次中均至少 1/9。是否适合更新还需结合改善幅度。','',
           '| SAC 状态 | 原教师定向片段比例 | 11 · 00/0040 净空 | 23 · 02/0001 右 2 | 23 · 02/0040 右 2 | 过筛 |','|---|---:|---|---|---|---|']
    for mode in MODES:
        for pct in RATIOS:
            scores=[counts(c,mode,pct) for c in cases]
            eligible=min(scores[0])==9 and min(scores[1]+scores[2])>0
            gains=[[float(np.median([row['results'][str(i)][f'{mode}_{pct}']['gain'] for row in c['rows']]))
                    for i in range(3)] for c in cases]
            results.append(dict(mode=mode,percentage=pct,counts=scores,median_gains=gains,eligible=eligible))
            cols=['原抽样' if mode=='original' else '片段抽样',f'{pct}%',
                  *[' / '.join(map(str,v)) for v in scores],'是' if eligible else '否']
            lines.append('| '+' | '.join(cols)+' |')
    lines+=['','summary.json 收录所有格子的逐案例计数和余量变化中位数。案例 JSON 给出逐状态、逐重复的原余量、合计梯度映回的动作方向、候选动作验收及余量变化。']
    dump(OUT/'summary.json',results)
    (OUT/'report.md').write_text('\n'.join(lines)+'\n')


def main():
    prev.require_memory_limit()
    prev.install_guards()
    torch.set_num_threads(1)
    OUT.mkdir(exist_ok=True,parents=True)
    hashes={}
    for seed in (11,23):
        actor,critics,alpha=prev.networks(seed)
        before=[fingerprint(actor),fingerprint(critics)]
        assert before==read(attribution.OUT/'complete.json')['inputs'][f'seed_{seed}_actor_critic']
        data,source,_,_=segments.prepare(seed)
        grads=[factorial(actor,critics,alpha,data,source,seed,i) for i in segments.REPEATS]
        for job in inputs():
            if job[0]==seed and (seed,job[2]['case']) in attribution.TARGETS:
                evaluate(job,actor,grads)
        assert before==[fingerprint(actor),fingerprint(critics)]
        hashes[str(seed)]=before
        del data,grads
    report()
    dump(OUT/'complete.json',dict(device=torch.cuda.get_device_name(),actor_updates=0,critic_updates=0,
         ratios=RATIOS,sac_samplers=MODES,weights=hashes,source_sha256=sha(__file__),repetitions=3,batches=64))


if __name__=='__main__':
    main()
