"""Frozen paired mechanistic test of independent, R2 teacher events."""
import numpy as np
import torch
from tools.gfr34_segment_swap import prev, segments, read, dump, inputs, fingerprint, sha
from tools.gfr34_segment_swap import OUT as DISCOVERY
from tools.gfr35_collect_events import OUT, qualifies
from tools.gfr14_collision_features import action_features


def split_gate(x,a,critics):
    # This diagnostic keeps Q unchanged, exposing only the analytic switch derivative.
    c=x[:,168:252].reshape(-1,28,3)
    joint=c[:,:,0]+(c[:,:,1:]*a[:,None,:]).sum(-1)
    wall=action_features(x[:,128:168],a).reshape(-1,8,5)
    w=torch.minimum(wall[:,:,0],wall[:,:,3]).amin(1)/.01
    j=(joint.amin(1)+1e-9)/1e-5
    speed=(1.50002-((joint[:,:14]-x[:,100:114]*np.pi)/.005).abs().amax(1))/.005
    p=(.5+.5*torch.minimum(w,torch.minimum(j,speed))).clamp(0,1)
    length=x[:,252].clamp_min(1.)
    cycle=torch.round(x[:,39]*length)
    cost=.0001*(1+(a-x[:,33:35]).square().sum(-1))
    goal=(x[:,252]>0)&(cycle+1>=length)
    cont=torch.stack([torch.where(goal,1+10*(length-cycle).clamp(0,1)/length-cost,
                                   net.base(x[:,:252],a).ravel()) for net in critics])
    cont=torch.minimum(cont[0],cont[1])
    q=(1-p)*(-10-cost)+p*cont
    torch.testing.assert_close(q,prev.qvalue(critics,x,a).ravel())
    g=torch.autograd.grad(q.sum(),a,retain_graph=True)[0]
    ggate=torch.autograd.grad((p*(cont+10+cost).detach()).sum(),a,retain_graph=True)[0]
    norm=lambda v: v.detach().norm(dim=-1).cpu().tolist()
    return ggate,dict(p=p.detach().tolist(),limiter=torch.stack((w,j,speed)).argmin(0).tolist(),
                      joint=joint.argmin(1).tolist(),r2_next_mrad=(1000*joint[:,22]).detach().tolist(),
                      gate_grad=norm(ggate),other_grad=norm(g-ggate),full_grad=norm(g))


def clean(ids, masks, rep, mode):
    # Preserve the source, and replace whole linked windows in the segmented sampler.
    rng=np.random.default_rng(351900+rep)
    st,li,oo=[ids[mode+'_'+k].copy() for k in ('static','live','student')]
    ms,ml,mo=masks
    counts=[]
    for b in range(len(st)):
        changes=0
        def replace(a, mask, lo, hi, width):
            nonlocal changes
            part=a[lo:hi].reshape(-1,width)
            bad=mask[part].any(1)
            if bad.any():
                part[bad]=part[rng.choice(np.flatnonzero(~bad),bad.sum())]
                changes+=int(bad.sum())*width
        width=4 if mode=='all_segments' else 1
        for lo,hi in ((0,80),(80,96),(96,112)):
            replace(st[b],ms,lo,hi,width)
        if mode=='all_segments':
            ctx=oo[b,:48].reshape(16,3)
            bad=ml[li[b]]|mo[ctx].any(1)
            if bad.any():
                good=rng.choice(np.flatnonzero(~bad),bad.sum())
                li[b,bad]=li[b,good]; ctx[bad]=ctx[good]; changes+=4*int(bad.sum())
            replace(oo[b],mo,48,128,4)
        else:
            replace(li[b],ml,0,16,1); replace(oo[b],mo,0,128,1)
        assert not(ms[st[b]].any() or ml[li[b]].any() or mo[oo[b]].any())
        counts.append(changes)
    return (st,li,oo),sum(counts)


def evaluate(seed,actor,vec):
    output={}
    for job in inputs():
        s,_,rec,_,_=job
        if s!=seed or rec['case'] not in ({'development_00/traj_0040'} if seed==11 else
                                           {'development_02/traj_0001','development_02/traj_0040'}):
            continue
        stem=f's{seed}__'+rec['case'].replace('/','__')
        diag=read(prev.OUT/(stem+'.json'))
        geo=prev.LocalGeometry(rec['true_model'])
        env=prev.make_env(rec)
        try:
            with np.load(prev.REPLAY/(stem+'.npz')) as z:
                states,features,actions=z['states'],z['features'],z['actions']
            out={}
            for ref in diag['rows']:
                i=ref['step']-1
                constraint=diag['constraint']
                a=actions[i,1]
                ok,base=prev.physics(env,states[i],geo,a,constraint)
                assert ok and abs(base-ref['base_margin'])<1e-6
                cache={}
                parts=prev.projected_grads(actor,features[i,:128],vec).reshape(-1,3,2)
                for name,terms in zip(NAMES,parts):
                    results={}
                    for label,v in [('total',terms.sum(0)),('q',terms[0])]:
                        act=prev.moved(a,v)
                        key=act.tobytes()
                        if key not in cache:
                            cache[key]=prev.physics(env,states[i],geo,act,constraint)
                        passed,margin=cache[key]
                        results[label]=dict(gain=margin-base,correct=bool(passed and margin-base>1e-6),passed=passed)
                    out.setdefault(name,[]).append(dict(step=i+1,base=base,**results,
                        slopes=(terms@ref['physical_gradient']).tolist()))
            assert all(len(v)==9 for v in out.values())
            output[rec['case']]=out
        finally:
            env.close()
    return output


def run(seed,events):
    actor,critics,alpha=prev.networks(seed)
    params=tuple(actor.parameters())
    weights=[fingerprint(actor),fingerprint(critics)]
    data,_,_,_=segments.prepare(seed)
    sx,sa,tx,ta,ox=data
    ranked=read(DISCOVERY/'ranked.json')[:3]
    begins=[r['after']['from_step']-1577 for r in ranked]
    slots={r['batch']-1:(4*(r['slot']-1),offset) for r,offset in zip(ranked,begins)}
    refrow=ranked[0]['after']['row']-begins[0]
    orig=sx[refrow:refrow+5]
    assert qualifies(orig[:,122].cpu().numpy()*np.pi*1000)
    # Exclude the discovery neighborhood in all sources, even if trajectory IDs alias.
    def mask(x):
        phase=(x[:,39]*x[:,-1]).round()+1
        return ((x[:,40:64]==orig[0,40:64]).all(1)&(phase>=1520)&(phase<=1620)).cpu().numpy()
    masks=[mask(x) for x in (sx,tx,ox)]
    donors=[]
    for e in events:
        assert sha(e['file'])==e['feature_sha'] and qualifies(e['mrad'])
        with np.load(e['file']) as f:
            donors.append(prev.tensor(f['features']))
    assert all(not mask(x).any() for x in donors)
    donors.append(orig) # clearly isolated positive control
    for rep in range(3):
        with np.load(segments.OUT/f'indices_{seed}_{rep}.npz') as f:
            indices={k:f[k] for k in f}
        normal,cn=clean(indices,masks,rep,'original')
        seg,cs=clean(indices,masks,rep,'all_segments')
        for mode in ('retention','discovery'):
            st,li,oo=normal if mode=='retention' else seg
            bcst=seg[0].copy()
            if mode=='discovery':
                bcst[:,:80]=normal[0][:,:80]
            bcli=seg[1]
            torch.manual_seed(271828+seed+rep*10000)
            tape=[]
            for _ in range(64):
                tape.append(torch.cuda.get_rng_state())
                torch.empty((256,2),device=prev.DEVICE).normal_()
            sums={}
            diagnostics={}
            for b in range(64):
                bc=prev.flat_grad(-(actor(torch.cat((sx[bcst[b]],tx[bcli[b]]))[:,:128])-
                                    torch.cat((sa[bcst[b]],ta[bcli[b]]))).square().mean(),params)
                x0=torch.cat((sx[st[b]],tx[li[b]],ox[oo[b]]))
                def batch(x,inspect):
                    torch.cuda.set_rng_state(tape[b])
                    a,lp=actor.sample(x[:,:128])
                    gq=prev.flat_grad(prev.qvalue(critics,x,a).mean(),params,True)
                    gh=prev.flat_grad(-alpha*lp.mean(),params,inspect)
                    mat=torch.stack((gq,gh,bc))
                    def clip(v):
                        return (v*(1./(v.sum(0).norm()+1e-6)).clamp(max=1)).double()/64
                    if not inspect:
                        return clip(mat),None,None
                    pos,_=slots[b]; sl=slice(pos,pos+4); sub=a[sl]
                    gg,info=split_gate(x[sl],sub,critics)
                    gate=prev.flat_grad((gg.detach()*sub).sum()/256,params)
                    off=mat.clone();off[0]-=gate
                    return clip(mat),clip(off),info
                base,off,info=batch(x0,b in slots)
                if b==0:
                    sums={n:torch.zeros_like(base) for n in NAMES}
                if b not in slots:
                    for n in sums:
                        sums[n]+=base
                    continue
                pos,start=slots[b]
                diagnostics[f'{b+1}_base']=info
                sums['base']+=base;sums['base_off']+=off
                for j,donor in enumerate(donors,1):
                    x=x0.clone()
                    x[pos:pos+4]=donor[start:start+4]
                    full,off,info=batch(x,True)
                    sums[f'e{j}']+=full;sums[f'e{j}_off']+=off
                    diagnostics[f'{b+1}_e{j}']=info
            vec=torch.cat([sums[k].float() for k in NAMES])
            cases=evaluate(seed,actor,vec)
            assert weights==[fingerprint(actor),fingerprint(critics)]
            dump(OUT/f's{seed}_r{rep+1}_{mode}.json',dict(cases=cases,gate=diagnostics,weights=weights,
                    cleaned_rows=dict(uniform=cn,segment=cs),rep=rep+1,seed=seed,mode=mode))
            print(seed,rep+1,mode,flush=True)


NAMES=['base','base_off']+[f'e{j}{s}' for j in range(1,5) for s in ('','_off')]

if __name__=='__main__':
    prev.require_memory_limit()
    prev.install_guards()
    torch.set_num_threads(1)
    events=read(OUT/'events.json')
    assert len(events)==len({e['case'].split('/')[0] for e in events})==len({e['case'].split('/')[1] for e in events})==3
    for seed in (23,11):
        run(seed,events)
    dump(OUT/'complete.json',dict(actor_updates=0,critic_updates=0,device=torch.cuda.get_device_name(),
         source_sha256=sha(__file__),events_sha256=sha(OUT/'events.json')))
