"""Frozen-checkpoint common-data and critic-gradient diagnostics; no updates."""
import json
from pathlib import Path
import numpy as np
import torch
from torch.nn import functional as F
from tools.gfr3_sac import Critic, GaussianActor, GAMMA
from tools.gfr20_feedback_integrity_audit import ARMS, OUT, KEYS, stats, sha


def load(folder, step):
    saved=torch.load(folder/f'sac_{step:06d}.pt',map_location='cuda',weights_only=True)
    actor=GaussianActor(np.zeros(128),np.ones(128)).cuda()
    actor.load_state_dict(saved['actor'])
    nets=[]
    for key in ['q1','q2','target1','target2']:
        net=Critic(np.zeros(128),np.ones(128)).cuda()
        net.load_state_dict(saved[key]); nets.append(net)
    return actor,nets


def main():
    assert torch.cuda.is_available()
    torch.set_num_threads(1)
    report={}
    for arm,folder in ARMS.items():
        with np.load(folder/'replay_020000.npz') as data:
            reference={key:data['online_'+key] for key in KEYS}
            prior_success={key:data['prior_'+key][data['prior_terminals'][:,0]==1] for key in KEYS}
        ids=np.flatnonzero(reference['rewards'][:,0]<-9)
        reference_reject={k:v[ids] for k,v in reference.items()}
        rows=[]
        for step in [20000,40000,60000,80000,100000]:
            checkpoint=folder/f'sac_{step:06d}.pt'
            if not (folder/f'evaluation_{step:06d}').exists():continue
            digest=sha(checkpoint)
            actor,nets=load(folder,step)
            row={'step':step,'fixed_20k_probe':{}}
            with torch.no_grad():
                for kind,data in [('reject',reference_reject),('success',prior_success)]:
                    x,a,y=[torch.as_tensor(data[k],device='cuda') for k in KEYS[:3]]
                    q=torch.minimum(nets[0](x,a),nets[1](x,a))
                    row['fixed_20k_probe'][kind]=dict(prediction=stats(q.cpu().numpy()),
                        target=stats(y.cpu().numpy()),mae=float((q-y).abs().mean()))
            if step in [20000,80000]:
                with np.load(folder/f'replay_{step:06d}.npz') as data:
                    arrays={label:tuple(data[label+'_'+k] for k in KEYS) for label in ['prior','online']}
                params=list(nets[0].parameters())+list(nets[1].parameters())
                rng=np.random.default_rng(101)
                torch.manual_seed(101)
                gradients=[]
                for repeat in range(16):
                    chosen={label:rng.integers(len(v[0]),size=128) for label,v in arrays.items()}
                    x,a,y,n,t=[torch.as_tensor(np.concatenate([arrays[label][i][chosen[label]] for label in arrays]),device='cuda') for i in range(5)]
                    with torch.no_grad():
                        u,_=actor.sample(n)
                        target=y+GAMMA*(1-t)*torch.minimum(nets[2](n,u),nets[3](n,u))
                    ended=t[:,0].bool()
                    if not ended.any() or ended.all():continue
                    q1,q2=nets[0](x,a),nets[1](x,a)
                    per=.5*((q1-target).square()+(q2-target).square())[:,0]
                    # These components sum to the actual full-batch critic loss.
                    gt=torch.autograd.grad(per[ended].sum()/256,params,retain_graph=True)
                    gn=torch.autograd.grad(per[~ended].sum()/256,params)
                    gt=torch.cat([g.flatten() for g in gt]);gn=torch.cat([g.flatten() for g in gn])
                    normt,normn=gt.norm(),gn.norm()
                    dot=torch.dot(gt,gn)
                    gradients.append(dict(terminal_count=int(ended.sum()),terminal_loss=float(per[ended].sum().detach()/256),
                        nonterminal_loss=float(per[~ended].sum().detach()/256),
                        weighted_terminal_gradient_norm=float(normt),weighted_nonterminal_gradient_norm=float(normn),
                        component_cosine=float(dot/(normt*normn).clamp_min(1e-20)),
                        total_descent_increases_terminal_loss_locally=bool(torch.dot(gt,gt+gn)<0)))
                row['gradient_diagnostic']=dict(batches=gradients,
                    caution='Raw frozen loss gradients, not an Adam update or a causal intervention; terminal/nonterminal rows are sampled with the original 128+128 sampler.')
            assert sha(checkpoint)==digest
            rows.append(row)
        report[arm]=rows
    (OUT/'fixed_probe.json').write_text(json.dumps(report,indent=2)+'\n')
    print('fixed probe and gradient audit complete',flush=True)


if __name__=='__main__':main()
