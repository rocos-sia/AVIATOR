"""Identify which differentiable inputs of the fixed Critic give an event leverage."""
import numpy as np
import torch
from torch.nn import functional as F
from tools.gfr35_event_transfer import OUT, DISCOVERY, read, dump, prev, segments, clean, action_features, sha
from tools.gfr34_segment_swap import dev


def channels(critics,x,a):
    state=x[:,:128]
    c=x[:,168:252].reshape(-1,28,3)
    joint=c[:,:,0]+(c[:,:,1:]*a[:,None,:]).sum(-1)
    wall=action_features(x[:,128:168],a)
    scaled=(joint/.005).clamp(-10,10)
    direct=a.detach().requires_grad_()
    detached_wall=wall.detach().requires_grad_()
    detached_joint=scaled.detach().requires_grad_()
    values=[]
    for critic in critics:
        base=critic.base
        inp=torch.cat(((state-base.base.mean)/base.base.scale,direct),dim=-1)
        h=base.base.net[0](inp)+F.linear(detached_wall,base.geometry_weight)+F.linear(detached_joint,base.joint_weight)
        values.append(base.base.net[1:](h).ravel())
    wall_view=wall.reshape(-1,8,5)
    w=torch.minimum(wall_view[:,:,0],wall_view[:,:,3]).amin(1)/.01
    j=(joint.amin(1)+1e-9)/1e-5
    speed=(1.50002-((joint[:,:14]-state[:,100:114]*np.pi)/.005).abs().amax(1))/.005
    p=(.5+.5*torch.minimum(w,torch.minimum(j,speed))).clamp(0,1)
    assert not ((state[:,39]*x[:,-1]).round()+1>=x[:,-1]).any()
    cost=.0001*(1+(a-state[:,33:35]).square().sum(-1))
    q=(1-p)*(-10-cost)+p*torch.minimum(*values)
    ref=prev.qvalue(critics,x,a).ravel()
    torch.testing.assert_close(q,ref)
    ga,gd,gw,gj=torch.autograd.grad(q.sum(),(a,direct,detached_wall,detached_joint),retain_graph=True)
    def derivative(loss):
        return torch.autograd.grad(loss,a,retain_graph=True)[0]
    g_wall=derivative((wall*gw).sum())
    g_j2=derivative((scaled[:,22]*gj[:,22]).sum())
    g_other=derivative((scaled*gj).sum())-g_j2
    result=[ga,gd,g_wall,g_j2,g_other]
    torch.testing.assert_close(sum(result),derivative(ref.sum()),atol=1e-4,rtol=.0001)
    return result


def main():
    prev.require_memory_limit()
    torch.set_num_threads(1)
    actor,critics,alpha=prev.networks(23)
    params=tuple(actor.parameters())
    rows,jac=dev(actor)
    slopes=np.array([r[-1] for r in rows])
    data,_,_,_=segments.prepare(23)
    sx,sa,tx,ta,ox=data
    ranked=read(DISCOVERY/'ranked.json')[:3]
    orig_start=ranked[0]['after']['row']-(ranked[0]['after']['from_step']-1577)
    orig=sx[orig_start:orig_start+5]
    masks=[]
    for x in (sx,tx,ox):
        phase=(x[:,39]*x[:,-1]).round()+1
        masks.append(((x[:,40:64]==orig[0,40:64]).all(1)&(phase>=1520)&(phase<=1620)).cpu().numpy())
    donors={}
    for j,e in enumerate(read(OUT/'events.json'),1):
        with np.load(e['file']) as z:
            donors[f'e{j}']=prev.tensor(z['features'])
    donors['e4']=orig
    out=[]
    for rep in range(3):
        with np.load(segments.OUT/f'indices_23_{rep}.npz') as f:
            ids=dict(f)
        normal,_=clean(ids,masks,rep,'original')
        (st,li,oo),_=clean(ids,masks,rep,'all_segments')
        torch.manual_seed(271828+23+rep*10000)
        rng=[]
        for b in range(64):
            rng.append(torch.cuda.get_rng_state())
            torch.empty((256,2),device=prev.DEVICE).normal_()
        for r in ranked:
            b=r['batch']-1;pos=(r['slot']-1)*4; offset=r['after']['from_step']-1577
            idx=np.r_[normal[0][b,:80],st[b,80:]]
            bc=prev.flat_grad(-(actor(torch.cat([sx[idx],tx[li[b]]])[:,:128])-torch.cat([sa[idx],ta[li[b]]])).square().mean(),params)
            for name in ['base',*donors]:
                x=torch.cat([sx[st[b]],tx[li[b]],ox[oo[b]]])
                sl=slice(pos,pos+4)
                if name!='base':
                    x[sl]=donors[name][offset:offset+4]
                torch.cuda.set_rng_state(rng[b])
                a,lp=actor.sample(x[:,:128])
                q=prev.flat_grad(prev.qvalue(critics,x,a).mean(),params,True)
                h=prev.flat_grad(-alpha*lp.mean(),params,True)
                factor=(1./((bc+h+q).norm()+1e-6)).clamp(max=1)/64
                sub=a[sl]
                pieces=channels(critics,x[sl],sub)
                # Counterfactual with the predicted local R2 slope in place of dQ/da.
                # One maps equal-length physical directions, one preserves each measured Q norm.
                physical=x[sl,168:252].reshape(-1,28,3)[:,22,1:]*1000
                unit=F.normalize(physical,dim=1)
                total=sum(pieces).detach()
                cosine=F.cosine_similarity(total,physical,dim=1)
                angles=cosine.detach().cpu().tolist()
                shadow=[unit,unit*total.norm(dim=1,keepdim=True)]
                raw=torch.stack([prev.flat_grad((g.detach()*sub).sum()/256,params,True) for g in pieces+shadow])
                proj=(raw.double()@jac.T.double()*factor).cpu().numpy().reshape(7,18,2)
                out.append(dict(rep=rep+1,batch=b+1,slot=int(pos/4)+1,donor=name,
                            slopes=(proj[:5]*slopes).sum(-1).tolist(),oracle_slopes=(proj[5:]*slopes).sum(-1).tolist(),
                            local_cos=angles,actions=sub.detach().cpu().tolist(),physical=physical.detach().cpu().tolist(),norms=[g.detach().norm(dim=1).tolist() for g in pieces]))
    dump(OUT/'channels.json',dict(channels=['analytic_gate_and_cost','direct_action','clearance_features','R2_upper_feature','other_joint_features'],
                                rows=out,source_sha256=sha(__file__)))


if __name__=='__main__':
    main()
