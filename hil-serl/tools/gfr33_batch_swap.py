"""Cross SAC states, common Gaussian noise and imitation batches at the frozen seed-23 checkpoint."""
from itertools import product
from pathlib import Path

import numpy as np
import torch
from tools import gfr32_decoupled_sampling as prior
from tools.gfr31_demo_source_attribution import segments, prev, sha, read, dump, inputs, fingerprint

OUT = Path('outputs/gfr33_batch_swap_20261201')
SEED = 23
DRAWS = (0, 1)
CASES = ('development_02/traj_0001', 'development_02/traj_0040')
KEYS = list(product(DRAWS, repeat=3))  # imitation, SAC states, SAC noise


def key(b, s, n):
    return f'B{b+1}S{s+1}N{n+1}'


def get_batches():
    indices = []
    for rep in DRAWS:
        path = segments.OUT/f'indices_{SEED}_{rep}.npz'
        assert sha(path) == read(prior.attribution.OUT/'complete.json')['inputs'][str(path)]
        with np.load(path) as z:
            indices.append({name:z[name] for name in ('original_static','all_segments_static','all_segments_live','all_segments_student')})
    return indices


def gradients(actor,critics,alpha,data,source,indices):
    sx,sa,tx,ta,ox = data
    params = tuple(actor.parameters())
    bc,policy,tapes = [],{},[]
    for rep in DRAWS:
        idx = indices[rep]
        # Only the 80 original-teacher imitation rows use the unstratified sampler.
        si = np.column_stack((idx['original_static'][:,:80],idx['all_segments_static'][:,80:]))
        assert np.all(source[si] == np.repeat([0,1,2],[80,16,16])[None,:])
        batch_bc = []
        for static,live in zip(si,idx['all_segments_live']):
            x=torch.cat((sx[static],tx[live]))
            a=torch.cat((sa[static],ta[live]))
            loss=(actor(x[:,:128])-a).square().mean()
            batch_bc.append(prev.flat_grad(-loss,params))
        bc.append(torch.stack(batch_bc))
        torch.manual_seed(271828+SEED+rep*10000)
        tapes.append(torch.stack([torch.empty((256,2),device=prev.DEVICE).normal_() for _ in range(prev.BATCHES)]))
    np.savez_compressed(OUT/'noise.npz',**{f'repeat_{i+1}':t.cpu().numpy() for i,t in enumerate(tapes)})
    for s,n in product(DRAWS,repeat=2):
        torch.manual_seed(271828+SEED+n*10000)
        idx=indices[s]
        components=[]
        for i,(st,li,student) in enumerate(zip(idx['all_segments_static'],idx['all_segments_live'],idx['all_segments_student'])):
            x=torch.cat((sx[st],tx[li],ox[student]))
            sampled,logp=actor.sample(x[:,:128])
            # Verify the actual standardized noise at each aligned sample slot.
            with torch.no_grad():
                hidden=actor.net[:4]((x[:,:128]-actor.mean)/actor.scale)
                std=actor.log_std(hidden).clamp(-5.,1.).exp()
                check=(actor.net[4](hidden)+tapes[n][i]*std).tanh()
                torch.testing.assert_close(check,sampled,rtol=0,atol=0)
            q=prev.flat_grad(prev.qvalue(critics,x,sampled).mean(),params,True)
            entropy=prev.flat_grad(-alpha*logp.mean(),params)
            components.append(torch.stack((q,entropy)))
        policy[s,n]=torch.stack(components)
    vectors=[]
    for b,s,n in KEYS:
        pieces=torch.cat((policy[s,n],bc[b][:,None,:]),dim=1)
        total=pieces.sum(dim=1)
        clip=(1./(total.norm(dim=1,keepdim=True)+1e-6)).clamp(max=1.)
        vectors.append((pieces*clip[:,None,:]).double().mean(0).float())
    return torch.cat(vectors,dim=0)


def evaluate(job,actor,vectors):
    _,_,rec,_,_=job
    stem='s23__'+rec['case'].replace('/','__')
    reference=read(prior.OUT/(stem+'.json'))
    previous=read(prev.OUT/(stem+'.json'))
    assert reference['constraint']=='R2 upper'
    env=prev.make_env(rec)
    geo=prev.LocalGeometry(rec['true_model'])
    rows=[]
    try:
        with np.load(prev.REPLAY/(stem+'.npz')) as z:
            states,features,actions,passed=[z[k] for k in ('states','features','actions','passed')]
        for ref,diag in zip(reference['rows'],previous['rows']):
            i=ref['step']-1
            assert diag['step']==ref['step'] and passed[i].all()
            obs=prev.unpack_state(env,states[i])
            np.testing.assert_allclose(obs,features[i,:128],atol=1e-6,rtol=0)
            a=actions[i,1]
            ok,base=prev.physics(env,states[i],geo,a,'R2 upper')
            assert ok and abs(base-ref['base_margin'])<1e-7
            results={}
            parts=prev.projected_grads(actor,obs,vectors).reshape(len(KEYS),3,2)
            for (b,s,n),terms in zip(KEYS,parts):
                v=terms.sum(axis=0)
                ok,margin=prev.physics(env,states[i],geo,prev.moved(a,v),'R2 upper')
                change=margin-base
                good=bool(ok and change>1e-6)
                if b==s==n:
                    old=ref['results'][str(b)]['all_segments_0']
                    np.testing.assert_allclose(v,old['vector'],atol=2e-5,rtol=4e-4)
                    assert old['good']==good and ok==old['passed'] and abs(change-old['gain'])<2e-5
                results[key(b,s,n)]=dict(gain=change,margin=margin,passed=ok,good=good,vector=v.tolist(),
                    component_vectors=terms.tolist(),component_margin_slopes=(terms@diag['physical_gradient']).tolist())
            rows.append(dict(step=i+1,base_margin=base,results=results))
        dump(OUT/(stem+'.json'),dict(case=rec['case'],rows=rows))
    finally:
        env.close()


def report():
    cases=[read(OUT/('s23__'+c.replace('/','__')+'.json')) for c in CASES]
    assert all(len(c['rows'])==9 for c in cases)
    lines=['# 种子 23 的 SAC 状态与噪声互换','',
       '沿用上轮的 SAC 片段抽样、原教师 0% 定向片段配置，每次 64 批。B 表示模仿批次，S 表示 SAC 状态批次，N 表示重参数化高斯噪声。1、2 表示原实验第 1、2 次重复。相同 N 在每批每个样本位置使用相同标准正态值，实际采样动作已逐项核验。S 改变时同一噪声经新状态的策略均值与标准差映射。模仿每批 128 条，SAC 每批 256 个状态。各组合都按原规则重新裁剪并求平均。','',
       '在两个开发案例各自相同的 9 个冻结快照，把合计梯度映回动作空间，沿该方向移动 0.05 并裁剪到动作范围。正确要求真实仿真单步通过且右 2 上限余量较原动作增加超过 0.000001 mrad。两个原始组合的动作方向、通过标志和余量变化均与上一轮核对。','',
       '| 模仿 | 状态 | 噪声 | 0001 正确/9 | 0001 余量变化中位数 (mrad) | 0040 正确/9 | 0040 余量变化中位数 (mrad) |',
       '|---:|---:|---:|---:|---:|---:|---:|']
    summary={}
    for b,s,n in KEYS:
        k=key(b,s,n)
        per_case=[]
        cells=[str(i+1) for i in (b,s,n)]
        for c in cases:
            vals=[r['results'][k] for r in c['rows']]
            count=sum(v['good'] for v in vals)
            g=float(np.median([v['gain'] for v in vals]))
            cells+=[str(count),f'{g:+.5f}']
            per_case.append(dict(case=c['case'],good=count,median_gain=g,accepted=sum(v['passed'] for v in vals),
                        median_component_slopes=np.median([v['component_margin_slopes'] for v in vals],axis=0).tolist()))
        summary[k]=per_case
        lines.append('| '+' | '.join(cells)+' |')
    lines+=['','各案例 JSON 包含每一步的原余量、候选余量、验收结果，以及 Q、熵、模仿三项按实际权重和同一裁剪系数映回动作空间的向量。noise.npz 保存两次各 64 批的标准正态噪声。']
    dump(OUT/'summary.json',summary)
    (OUT/'report.md').write_text('\n'.join(lines)+'\n')


def main():
    prev.require_memory_limit()
    prev.install_guards()
    torch.set_num_threads(1)
    OUT.mkdir(parents=True,exist_ok=True)
    actor,critics,alpha=prev.networks(SEED)
    before=[fingerprint(actor),fingerprint(critics)]
    assert before==read(prior.OUT/'complete.json')['weights'][str(SEED)]
    data,source,_,_=segments.prepare(SEED)
    vectors=gradients(actor,critics,alpha,data,source,get_batches())
    for job in inputs():
        if job[0]==SEED and job[2]['case'] in CASES:
            evaluate(job,actor,vectors)
    assert before==[fingerprint(actor),fingerprint(critics)]
    report()
    dump(OUT/'complete.json',dict(source_sha256=sha(__file__),weights=before,actor_updates=0,critic_updates=0,
        states=18,cells=8,device=torch.cuda.get_device_name(),noise_sha256=sha(OUT/'noise.npz')))


if __name__=='__main__':
    main()
