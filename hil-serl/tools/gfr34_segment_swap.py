"""Exact clipped-gradient block substitutions, with fixed B2 and N2 at seed 23."""
from pathlib import Path
import numpy as np
import torch
from tools import gfr33_batch_swap as swap
from tools.gfr33_batch_swap import prev,segments,sha,read,dump,inputs,fingerprint

OUT=Path('outputs/gfr34_segment_swap_20261201')
# Original 256 slots: 112 static, 16 live, 48 student context, 80 independent student.
ATOMS=([np.arange(j,j+4) for j in range(0,112,4)]+[np.array([j]) for j in range(112,128)]
       +[np.arange(j,j+3) for j in range(128,176,3)]+[np.arange(j,j+4) for j in range(176,256,4)])
GROUPS=([[i] for i in range(28)]+[[i,i+16] for i in range(28,44)]+[[i] for i in range(60,80)])
NAMES=['teacher']*20+['recovery']*4+['braking']*4+['takeover']*16+['student']*20
CASES=swap.CASES


def dev(actor):
    rows=[]
    for job in inputs():
        if job[0]!=23 or job[2]['case'] not in CASES: continue
        rec=job[2]
        stem='s23__'+rec['case'].replace('/','__')
        ref=read(swap.OUT/(stem+'.json'))
        dg=read(prev.OUT/(stem+'.json'))
        with np.load(prev.REPLAY/(stem+'.npz')) as z:
            xx,states,actions=z['features'],z['states'],z['actions']
        for r,d in zip(ref['rows'],dg['rows']):
            i=r['step']-1
            assert r['step']==d['step']
            rows.append((rec,r,xx[i,:128],states[i],actions[i,1],d['physical_gradient']))
    rows.sort(key=lambda r:(r[0]['case'],r[1]['step']))
    assert len(rows)==18
    jac=[]
    for _,_,obs,_,_,_ in rows:
        a=actor(prev.tensor(obs))
        jac.extend(prev.flat_grad(a[i],tuple(actor.parameters()),i==0) for i in range(2))
    return rows,torch.stack(jac)


def atom_grad(loss,params):
    eye=torch.eye(len(loss),device=loss.device)
    chunks=[]
    for grad in eye.split(8):
        g=torch.autograd.grad(loss,params,grad_outputs=grad,is_grads_batched=True,retain_graph=True,allow_unused=True)
        chunks.append(torch.cat([v.reshape(len(grad),-1) if v is not None else
                        torch.zeros(len(grad),p.numel(),device=loss.device) for v,p in zip(g,params)],dim=1))
    return torch.cat(chunks)


def calc(actor,critics,alpha,data,ids,jac):
    sx,sa,tx,ta,ox=data
    params=tuple(actor.parameters())
    gram,projected,standalone=[],[],[]
    with np.load(swap.OUT/'noise.npz') as z:
        noise=prev.tensor(z['repeat_2'])
    membership=np.zeros((80,256),np.float32)
    for j,cols in enumerate(ATOMS): membership[j,cols]=1./256
    weights=prev.tensor(membership)
    for b in range(64):
        i2=ids[1]
        st=np.r_[i2['original_static'][b,:80],i2['all_segments_static'][b,80:]]
        li=i2['all_segments_live'][b]
        bx=torch.cat([sx[st],tx[li]])[:,:128]
        ba=torch.cat([sa[st],ta[li]])
        bc=prev.flat_grad(-(actor(bx)-ba).square().mean(),params)
        each=[]
        for idx in ids:
            x=torch.cat([sx[idx['all_segments_static'][b]],tx[idx['all_segments_live'][b]],ox[idx['all_segments_student'][b]]])
            hidden=actor.net[:4]((x[:,:128]-actor.mean)/actor.scale)
            loc=actor.net[4](hidden); scale=actor.log_std(hidden).clamp(-5,1).exp()
            raw=loc+noise[b]*scale
            a=raw.tanh()
            dist=torch.distributions.Normal(loc,scale)
            logp=(dist.log_prob(raw)-2*(np.log(2.)-raw-torch.nn.functional.softplus(-2.*raw))).sum(1)
            q=prev.qvalue(critics,x,a)
            dq=torch.autograd.grad(q.sum(),a,retain_graph=True)[0].detach()
            # Exact chain rule at frozen parameters, avoiding second-order derivatives.
            qg=atom_grad(weights@((dq*a).sum(1)),params)
            hg=atom_grad(weights@(-alpha*logp),params)
            each.append((qg,hg))
        q1,h1=each[0];q2,h2=each[1]
        base=torch.stack((q2.sum(0),h2.sum(0),bc))
        delta=torch.stack((q1-q2,h1-h2),dim=1)
        raw=torch.cat([base.sum(0,keepdim=True),delta.sum(1)]).double()
        gram.append((raw@raw.T).cpu().numpy())
        jj=jac.T.double()
        zp=torch.zeros(80,1,bc.numel(),device=bc.device)
        p=torch.cat([base[None],torch.cat([delta,zp],1)])
        projected.append((p.double()@jj).cpu().numpy().reshape(81,3,18,2))
        standalone.append(torch.stack([q1.double()@jj,q2.double()@jj]).cpu().numpy().reshape(2,80,18,2))
    return np.stack(gram),np.stack(projected),np.stack(standalone)


def provenance(data,ids):
    sx,sa,tx,_,ox=[v.cpu().numpy() for v in data]
    _,files=segments.static_cases(sx,sa)
    root=prev.ROOT/'seed_23'
    events=[r for r in (readline for readline in map(__import__('json').loads,(root/'takeovers.jsonl').read_text().splitlines())) if r['intervened']]
    with np.load(root/'student_40000.npz') as z: terminal=z['terminal'].ravel().astype(bool)
    with np.load(root/'teacher_40000.npz') as z: tt=z['terminal'].ravel().astype(bool)
    end=terminal.copy()
    eventpos=np.array([r['step']-1 for r in events])
    end[eventpos]=tt
    ep=np.r_[0,np.cumsum(end[:-1])]
    records=read(segments.ORIGINAL)['records']
    order=np.random.default_rng(23).permutation(len(records))
    cases=np.array([records[order[i%len(records)]]['case'] for i in ep])
    assert all(cases[k]==r['case'] for k,r in zip(eventpos,events))
    def label(x,ind,case):
        step=np.rint(x[ind,39]*x[ind,-1]).astype(int)+1
        assert np.all(np.diff(step)==1)
        m=x[ind,122]*np.pi*1000 # right J2 upper: 100+14+8
        return dict(case=str(case),from_step=int(step[0]),to_step=int(step[-1]),row=int(ind[0]),
                    r2_upper_start_mrad=float(m[0]),r2_upper_end_mrad=float(m[-1]))
    labels=[]
    for idx in ids:
        batch=[]
        for b in range(64):
            st=idx['all_segments_static'][b];liv=idx['all_segments_live'][b];oo=idx['all_segments_student'][b]
            groups=[]
            for g in range(64):
                if g<28:
                    ind=st[4*g:4*g+4];path=Path(files[ind[0]])
                    assert np.all(files[ind]==str(path))
                    tag=label(sx,ind,path.stem.split('_step')[0].replace('__','/'))
                    tag['file']=str(path)
                elif g<44:
                    j=g-28; idx1=liv[j];endpos=eventpos[idx1]
                    ind=np.r_[oo[3*j:3*j+3],endpos]
                    assert np.all(np.diff(ind)==1)
                    tag=label(ox,ind,cases[endpos])
                    tag['teacher_row']=int(idx1)
                else:
                    j=g-44; ind=oo[48+4*j:52+4*j]
                    tag=label(ox,ind,cases[ind[0]])
                tag['source']=NAMES[g]
                groups.append(tag)
            batch.append(groups)
        labels.append(batch)
    return labels


class Swaps:
    def __init__(self,gram,p,devrows):
        self.gram,self.p=gram,p
        self.slopes=np.array([r[-1] for r in devrows])
        self.zero=np.zeros((64,80))
        self.one=np.ones((64,80))

    def projected(self,mask):
        m=np.column_stack((np.ones(64),mask))
        norm2=np.einsum('bi,bij,bj->b',m,self.gram,m)
        scale=np.minimum(1.,1./(np.sqrt(np.maximum(norm2,0.))+1e-6))
        proj=np.einsum('bi,bicjk->bcjk',m,self.p)*scale[:,None,None,None]
        return proj.mean(0)

    def ranked(self):
        # Exact one-occurrence Q-direction change after recomputing that batch's clip.
        ref=self.p[:,0,0]
        g=self.gram
        oldclip=1./np.maximum(1.,np.sqrt(g[:,0,0])+1e-6)
        scores=[]
        for group in GROUPS:
            pos=np.array(group)+1
            nn=g[:,0,0]+2*g[:,0,pos].sum(1)+g[:,pos[:,None],pos].sum((1,2))
            scale=1./np.maximum(1.,np.sqrt(np.maximum(0.,nn))+1e-6)
            v=(ref+self.p[:,pos,0].sum(1))*scale[:,None,None]-ref*oldclip[:,None,None]
            # Only trajectory 0001 informs ranking; 0040 is a transfer check.
            scores.append(np.median((v[:,:9]*self.slopes[None,:9]).sum(-1),axis=1)/64.)
        return np.stack(scores,1)

    def mask(self,order):
        m=self.zero.copy()
        for b,g in order: m[b,GROUPS[g]]=1.
        return m


def evaluate(configs,rows,calc):
    projected={k:calc.projected(m) for k,m in configs.items()}
    output={k:[] for k in configs}
    for ci in range(2):
        rr=rows[ci*9:ci*9+9]
        rec=rr[0][0]
        env=prev.make_env(rec)
        geo=prev.LocalGeometry(rec['true_model'])
        try:
            for j,(_,ref,obs,state,a,slope) in enumerate(rr):
                pos=ci*9+j
                cached={}
                for k,parts in projected.items():
                    vector=parts[:,pos,:].sum(0)
                    if k in ('base','all'):
                        refkey='B2S2N2' if k=='base' else 'B2S1N2'
                        np.testing.assert_allclose(vector,ref['results'][refkey]['vector'],atol=4e-5,rtol=5e-4)
                    action=prev.moved(a,vector)
                    if action.tobytes() not in cached:
                        cached[action.tobytes()]=prev.physics(env,state,geo,action,'R2 upper')
                    ok,margin=cached[action.tobytes()]
                    gain=margin-ref['base_margin']
                    if k in ('base','all'):
                        assert ok==ref['results'][refkey]['passed'] and abs(ref['results'][refkey]['gain']-gain)<1e-5
                    output[k].append(dict(step=ref['step'],gain=gain,passed=ok,good=bool(ok and gain>1e-6),
                                     q_slope=float(parts[0,pos]@slope)))
        finally:
            env.close()
    return output


def stats(results):
    summary={}
    for k,vals in results.items():
        summary[k]=[dict(good=sum(x['good'] for x in batch),median_gain=float(np.median([x['gain'] for x in batch])),
                         q_positive=sum(x['q_slope']>0 for x in batch),median_q_slope=float(np.median([x['q_slope'] for x in batch])))
                    for batch in (vals[:9],vals[9:])]
    return summary


def main():
    prev.require_memory_limit();prev.install_guards();torch.set_num_threads(1)
    OUT.mkdir(parents=True,exist_ok=True)
    actor,critics,alpha=prev.networks(23)
    before=[fingerprint(actor),fingerprint(critics)]
    manifest=read(swap.OUT/'complete.json')
    assert before==manifest['weights'] and sha(swap.OUT/'noise.npz')==manifest['noise_sha256']
    data,source,_,_=segments.prepare(23)
    ids=swap.get_batches()
    labels=provenance(data,ids)
    rows,jac=dev(actor)
    gram,p,absq=calc(actor,critics,alpha,data,ids,jac)
    model=Swaps(gram,p,rows)
    sc=model.ranked()
    order=[(int(i//64),int(i%64)) for i in np.argsort(-sc.ravel(),kind='stable')]
    ranked=[]
    for b,g in order:
        aq=absq[b][:,GROUPS[g]].sum(1)
        score=(aq[:,:9]*model.slopes[None,:9]).sum(-1)
        ranked.append(dict(batch=b+1,slot=g+1,q_change=float(sc[b,g]),before=labels[1][b][g],after=labels[0][b][g],
                           q_first_raw=float(np.median(score[0])),q_second_raw=float(np.median(score[1]))))
    dump(OUT/'ranked.json',ranked)
    configs={'base':model.zero,'all':model.one}
    for k in dict.fromkeys(NAMES):
        configs[k]=model.mask([(b,g) for b in range(64) for g in range(64) if NAMES[g]==k])
    for k,sl in [('live_only',slice(28,44)),('context_only',slice(44,60))]:
        m=model.zero.copy();m[:,sl]=1;configs[k]=m
    for n in (1,2,3,4,8,16,32,64,128,256,512):
        configs[f'top{n}']=model.mask(order[:n])
    for i,(b,g) in enumerate(order[:8]):
        configs[f'single{i+1}']=model.mask([(b,g)])
    results=evaluate(configs,rows,model)
    summary=stats(results)
    # Use only the discovery trajectory to choose a tested prefix size.
    sizes=[1,2,3,4,8,16,32,64,128,256,512]
    chosen=next((n for n in sizes if summary[f'top{n}'][0]['good']==9),sizes[-1])
    selected=order[:chosen]
    check={'reverse':1.-model.mask(selected)}
    rng=np.random.default_rng(340023)
    for i in range(12):
        random=[]
        for b,g in selected:
            choices=[z for z in range(64) if NAMES[z]==NAMES[g] and (b,z) not in random]
            random.append((b,int(rng.choice(choices))))
        check[f'matched{i+1}']=model.mask(random)
    # Replace all occurrences of each of the top outgoing source records at these exact steps.
    for i,(b,g) in enumerate(selected[:4]):
        def identity(z):return (z['source'],z.get('file',''),z['row'])
        target=identity(labels[1][b][g])
        matches=[(bb,gg) for bb in range(64) for gg in range(64) if identity(labels[1][bb][gg])==target]
        check[f'same_outgoing{i+1}_{len(matches)}']=model.mask(matches)
    results.update(evaluate(check,rows,model))
    summary=stats(results)
    dump(OUT/'summary.json',summary);dump(OUT/'states.json',results)
    assert before==[fingerprint(actor),fingerprint(critics)]
    dump(OUT/'complete.json',dict(seed=23,actor_updates=0,critic_updates=0,weights=before,selected=chosen,
        selected_rows=chosen*4,slots=64*64,source_sha256=sha(__file__),device=torch.cuda.get_device_name()))
    print('done',chosen,flush=True)


if __name__=='__main__':
    main()
