"""Direct full-batch replay for the localized training interval and placement controls."""
import numpy as np
import torch
from tools import gfr34_segment_swap as core
from tools.gfr34_segment_swap import prev,swap,segments,read,dump,sha,fingerprint,OUT


def main():
    prev.require_memory_limit()
    prev.install_guards()
    torch.set_num_threads(1)
    actor,critics,alpha=prev.networks(23)
    before=[fingerprint(actor),fingerprint(critics)]
    assert before==read(OUT/'complete.json')['weights']
    data,_,_,_=segments.prepare(23)
    sx,sa,tx,ta,ox=data
    ids=swap.get_batches()
    rr=read(OUT/'ranked.json')
    selection=[(v['batch']-1,v['slot']-1) for v in rr[:3]]
    assert all(g<20 for _,g in selection)
    second=ids[1]
    data_x=[torch.cat([sx[idx['all_segments_static'][b]],tx[idx['all_segments_live'][b]],ox[idx['all_segments_student'][b]]])
            for idx in ids for b in range(64)]
    params=tuple(actor.parameters())
    dev,jac=core.dev(actor)
    bc=[]
    rngstates=[]
    torch.manual_seed(271828+23+10000)
    with np.load(swap.OUT/'noise.npz') as z:
        tape=prev.tensor(z['repeat_2'])
    for b in range(64):
        rngstates.append(torch.cuda.get_rng_state())
        torch.testing.assert_close(torch.empty_like(tape[b]).normal_(),tape[b],rtol=0,atol=0)
        st=np.r_[second['original_static'][b,:80],second['all_segments_static'][b,80:]]
        li=second['all_segments_live'][b]
        bx=torch.cat([sx[st],tx[li]])[:,:128];ba=torch.cat([sa[st],ta[li]])
        bc.append(prev.flat_grad(-(actor(bx)-ba).square().mean(),params))
    def batch(b,changes):
        x=data_x[64+b].clone()
        for orig_slot,dest_slot in changes:
            x[4*dest_slot:4*dest_slot+4]=data_x[b][4*orig_slot:4*orig_slot+4]
        torch.cuda.set_rng_state(rngstates[b])
        a,logp=actor.sample(x[:,:128])
        q=prev.flat_grad(prev.qvalue(critics,x,a).mean(),params,True)
        h=prev.flat_grad(-alpha*logp.mean(),params)
        mat=torch.stack((q,h,bc[b]))
        coef=(1./(mat.sum(0).norm()+1e-6)).clamp(max=1.)
        return ((mat*coef).double()@jac.T.double()).cpu().numpy().reshape(3,18,2)
    base=np.stack([batch(b,[]) for b in range(64)])
    def test(name,changes):
        v=base.copy()
        for b in {item[0] for item in changes}:
            v[b]=batch(b,[(i,j) for bb,i,j in changes if bb==b])
        configs[name]=v.mean(0)
    def in_region(tag):
        return (tag['source']=='teacher' and tag['case']=='train_02/traj_0000' and
                1577<=tag['from_step'] and tag['to_step']<=1581)
    configs={}
    test('base',[])
    test('top3',[(b,g,g) for b,g in selection])
    for relation in ('incoming','outgoing','either'):
        match=[]
        for r in rr:
            incoming,outgoing=in_region(r['after']),in_region(r['before'])
            if {'incoming':incoming,'outgoing':outgoing,'either':incoming or outgoing}[relation]:
                b,g=r['batch']-1,r['slot']-1
                match.append((b,g,g))
        test(relation,match)
    rng=np.random.default_rng(341023)
    placements={}
    for i in range(12):
        swaps=[]
        for b,g in selection:
            dest=int(rng.choice([d for d in range(20) if d!=g and (b,d) not in selection and
                                 not any(bb==b and dd==d for bb,_,dd in swaps)]))
            swaps.append((b,g,dest))
        name=f'new_positions{i+1}'
        placements[name]=swaps
        test(name,swaps)
    class Projected:
        def projected(self,k):
            return configs[k]
    results=core.evaluate({k:k for k in configs},dev,Projected())
    summary=core.stats(results)
    ref=read(OUT/'summary.json')
    for k in ('base','top3'):
        for a,b in zip(ref[k],summary[k]):
            assert a['good']==b['good'] and abs(a['median_gain']-b['median_gain'])<1e-5
    assert before==[fingerprint(actor),fingerprint(critics)]
    dump(OUT/'region_validation.json',dict(summary=summary,placements=placements,results=results,source_sha256=sha(__file__)))

if __name__=='__main__':
    main()
