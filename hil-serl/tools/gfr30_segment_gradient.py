"""Paired, zero-update gradient diagnostic with training-only contiguous approach segments."""
from collections import Counter, defaultdict
from pathlib import Path
import json

import numpy as np
import torch
from torch.nn import functional as F

from tools import gfr29_actor_critic_gradients as prev
from tools.gfr1_remount_evaluate import dump, sha
from tools.gfr3_train_sac_demo import fingerprint
from tools.gfr28_checkpoint_regression import inputs, read

OUT = Path('outputs/gfr30_segment_gradient_20261201')
WIDTH = 4
EDGES = [5., 20., 50., 100.]
REPEATS = (0, 1, 2)
MODES = ('original', 'demo_segments', 'all_segments')
ORIGINAL = Path('/home/sun/Documents/GitHub/AVIATOR/outputs/gfr_shared_distill_gpu_20261126/dataset/train.json')


def static_cases(x, actions):
    files = read(prev.ROOT/'preflight.json')['files']
    by_install = defaultdict(list)
    for filename, n in files.items():
        path = Path(filename)
        case = path.stem.split('_step')[0].replace('__','/')
        assert case.startswith('train_')
        by_install[case.split('/')[0]].append((path,case,n))
    labels, runs = [], []
    for install in sorted(by_install):
        for path,case,n in by_install[install]:
            offset=len(labels)
            with np.load(path) as f:
                np.testing.assert_array_equal(actions[offset:offset+n], f['actions'])
                np.testing.assert_array_equal(x[offset:offset+n,:128], f['observations'][:n])
            labels.extend([install]*n)
            runs.extend([str(path)]*n)
    assert len(labels)==len(x)
    return np.array(labels), np.array(runs)


def load_pool(path,nxt,term):
    with np.load(path) as z:
        return z['obs'],z['act'],z[nxt],z[term].ravel().astype(bool)


def continuous(x, nxt, terminal, runs):
    linked = (~terminal[:-1]) & (runs[1:] == runs[:-1]) & (nxt[:-1] == x[1:]).all(1)
    return np.flatnonzero(linked[:-2] & linked[1:-1] & linked[2:])+3


class SegmentPool:
    """Uniform joint + side, then populated margin band, then installation, then segment."""
    def __init__(self, x, endpoints, installs):
        groups=defaultdict(lambda:defaultdict(lambda:defaultdict(list)))
        self.inventory=Counter()
        self.installations=set()
        for i in endpoints:
            m=x[i-3:i+1,100:128].astype(float)*(1000*np.pi)
            approaching=(m[0]-m[-1]>.01)&((np.diff(m,axis=0)<0).sum(0)>=2)&(m[-1]>=-1e-5)&(m[-1]<100)
            if not approaching.any():
                continue
            j=int(np.where(approaching,m[-1],np.inf).argmin())
            band=int(np.searchsorted(EDGES,m[-1,j],side='right'))
            groups[j][band][installs[i]].append(int(i))
            self.inventory[(j,band)]+=1
            self.installations.add(installs[i])
        assert groups
        self.groups={j:{b:[np.asarray(v) for _,v in sorted(inst.items())] for b,inst in bins.items()} for j,bins in groups.items()}
        self.joints=sorted(self.groups)
        self.bands={j:sorted(bins) for j,bins in self.groups.items()}

    def sample(self,rng,n):
        out=[]
        for _ in range(n):
            j=self.joints[rng.integers(len(self.joints))]
            b=self.bands[j][rng.integers(len(self.bands[j]))]
            installs=self.groups[j][b]
            candidates=installs[rng.integers(len(installs))]
            out.append(candidates[rng.integers(len(candidates))])
        return np.array(out)

    def stats(self):
        def side(j):
            i=j%14
            return ('L' if i<7 else 'R')+str(i%7+1)+(' lower' if j<14 else ' upper')
        return dict(windows=sum(self.inventory.values()),installs=sorted(self.installations),
                    bins={side(j):[self.inventory[j,b] for b in range(4)] for j in self.joints})


def prepare(seed):
    root=prev.ROOT
    folder=root/f'seed_{seed}'
    sx,sa,sn,st=load_pool(root/'demonstrations.npz','nxt','term')
    with np.load(root/'demonstrations.npz') as z:
        source=z['source']
    ix,files=static_cases(sx,sa)
    static_ends=continuous(sx,sn,st,files)
    pools=[SegmentPool(sx,static_ends[source[static_ends]==kind],ix) for kind in range(3)]
    ox,oa,on,ot=load_pool(folder/'student_40000.npz','next_obs','terminal')
    tx,ta,tn,tt=load_pool(folder/'teacher_40000.npz','next_obs','terminal')
    geometry={}
    for install in sorted(set(ix)):
        signatures=np.unique(sx[ix==install,40:64],axis=0)
        assert len(signatures)==1 and signatures[0].tobytes() not in geometry
        geometry[signatures[0].tobytes()]=install
    train=read(ORIGINAL)['records']
    assert set(ix)=={r['case'].split('/')[0] for r in train}
    dev={j[2]['model_sha256'] for j in inputs()}
    assert not dev.intersection({sha(r['model']) for r in train})
    oi=np.array([geometry[x.tobytes()] for x in ox[:,40:64]])
    oe=continuous(ox,on,ot,oi)
    logs=[json.loads(l) for l in (folder/'takeovers.jsonl').read_text().splitlines()]
    events=[e for e in logs if e['intervened']]
    indices=np.array([e['step']-1 for e in events])
    np.testing.assert_array_equal(tx,ox[indices])
    np.testing.assert_allclose(ta,np.array([e['teacher_action'] for e in events]),rtol=0,atol=1e-7)
    assert all(e['case'].split('/')[0]==i for e,i in zip(events,oi[indices])) and ot[indices].all()
    follow=(~tt)&(indices+1<len(ox))
    np.testing.assert_array_equal(tn[follow],ox[indices[follow]+1])
    live_ends=np.intersect1d(oe,indices)
    pools += [SegmentPool(ox,live_ends,oi),SegmentPool(ox,oe,oi)]
    return (prev.tensor(sx),prev.tensor(sa),prev.tensor(tx),prev.tensor(ta),prev.tensor(ox)),source,indices,pools


def block(ends):
    return (ends[:,None]+np.arange(-3,1)).ravel()


def draws(seed,rep,source,indices,pools,n_student):
    # Independent streams for stratification, shared baseline indices and shared policy noise.
    rng=np.random.default_rng(314159+seed+rep*10000)
    seg=np.random.default_rng(781741+seed+rep*10000)
    ids=[np.flatnonzero(source==i) for i in range(3)]
    result={k:[] for k in MODES}
    for _ in range(prev.BATCHES):
        normal=np.concatenate([rng.choice(group,n) for group,n in zip(ids,(80,16,16))])
        live=rng.integers(len(indices),size=16)
        student=rng.integers(n_student,size=128)
        static=np.concatenate([block(p.sample(seg,n)) for p,n in zip(pools[:3],(20,4,4))])
        ends=pools[3].sample(seg,16)
        target=np.searchsorted(indices,ends)
        assert np.array_equal(indices[target],ends)
        contexts=(ends[:,None]+np.arange(-3,0)).ravel()
        whole=np.r_[contexts, block(pools[4].sample(seg,20))]
        assert len(whole)==128 and np.bincount(source[static],minlength=3).tolist()==[80,16,16]
        for k,sample in zip(MODES,[(normal,live,student),(static,target,student),(static,target,whole)]):
            result[k].append(sample)
    return result


def directions(actor,critics,alpha,data,index_batches,noise):
    sx,sa,tx,ta,ox=data
    torch.manual_seed(noise)
    params=tuple(actor.parameters())
    result=[]
    for static,live,student in index_batches:
        dx=torch.cat([sx[static],tx[live]])
        da=torch.cat([sa[static],ta[live]])
        x=torch.cat([dx,ox[student]])
        sampled,logp=actor.sample(x[:,:128])
        gq=prev.flat_grad(prev.qvalue(critics,x,sampled).mean(),params,True)
        gh=prev.flat_grad(-alpha*logp.mean(),params)
        gb=prev.flat_grad(-F.mse_loss(actor(dx[:,:128]),da),params)
        mat=torch.stack((gq,gb,gh))
        factor=(1./(mat.sum(0).norm()+1e-6)).clamp(max=1.)
        result.append(mat*factor)
    return torch.stack(result)


def evaluate(job, actor, gradients):
    seed,_,rec,_,_=job
    stem=f"s{seed}__{rec['case'].replace('/','__')}"
    old=read(prev.OUT/(stem+'.json'))
    env=prev.make_env(rec)
    geo=prev.LocalGeometry(rec['true_model'])
    rows=[]
    try:
        with np.load(prev.REPLAY/(stem+'.npz')) as z:
            states,features,pairs,passed=[z[k] for k in ('states','features','actions','passed')]
        for oldrow in old['rows']:
            i=oldrow['step']-1
            assert passed[i].all()
            state=states[i]
            obs=prev.unpack_state(env,state)
            np.testing.assert_allclose(features[i,:128],obs,atol=1e-6,rtol=0)
            a=pairs[i,1]
            ok,base=prev.physics(env,state,geo,a,old['constraint'])
            assert ok and abs(base-oldrow['base_margin'])<1e-7
            out={}
            for (rep,mode),mat in gradients.items():
                p=prev.projected_grads(actor,obs,mat).mean(0)
                direction=p.sum(0)
                if (rep,mode)==(0,'original'):
                    np.testing.assert_allclose(direction,oldrow['directions']['train_sum']['vector'],atol=1e-5,rtol=3e-5)
                ok,margin=prev.physics(env,state,geo,prev.moved(a,direction),old['constraint'])
                gain=margin-base
                good=bool(ok and gain>1e-6)
                if (rep,mode)==(0,'original'):
                    ref=oldrow['directions']['train_sum']
                    assert good==bool(ref['accepted'] and ref['delta_margin']>1e-6)
                    assert abs(gain-ref['delta_margin'])<1e-5
                out[f'{rep}_{mode}']=dict(good=good,passed=ok,gain=gain,vector=direction.tolist(),
                                          q=p[0].tolist(),bc=p[1].tolist(),entropy=p[2].tolist())
            rows.append(dict(step=i+1,base_margin=base,outcomes=out))
    finally:
        env.close()
    dump(OUT/(stem+'.json'),dict(seed=seed,case=rec['case'],constraint=old['constraint'],rows=rows))
    print(stem,flush=True)


def main():
    prev.require_memory_limit()
    prev.install_guards()
    torch.set_num_threads(1)
    OUT.mkdir(exist_ok=True,parents=True)
    for seed in (11,23):
        actor,critics,alpha=prev.networks(seed)
        before=(fingerprint(actor),fingerprint(critics))
        data,source,indices,pools=prepare(seed)
        dump(OUT/f'pools_{seed}.json',dict(zip(('teacher','recovery','braking','live','student'),[p.stats() for p in pools])))
        gradients={}
        for rep in REPEATS:
            plan=draws(seed,rep,source,indices,pools,len(data[-1]))
            np.savez_compressed(OUT/f'indices_{seed}_{rep}.npz',**{f'{mode}_{col}':np.stack([s[j] for s in batches])
                for mode,batches in plan.items() for j,col in enumerate(('static','live','student'))})
            for mode in MODES:
                mat=directions(actor,critics,alpha,data,plan[mode],271828+seed+rep*10000)
                # Mean commutes with the Jacobian. Keep original batches for exact baseline replay.
                gradients[rep,mode]=mat if (rep,mode)==(0,'original') else mat.double().mean(0,keepdim=True).float()
        for job in inputs():
            if job[0]==seed:
                evaluate(job,actor,gradients)
        assert before==(fingerprint(actor),fingerprint(critics))
        del gradients,mat,data
    dump(OUT/'complete.json',dict(device=torch.cuda.get_device_name(),actor_updates=0,critic_updates=0,
        hash=sha(__file__),batch_count=64,repeats=3,width=WIDTH,bins=EDGES,primary_mode='all_segments',
        primary_repeat=0,threshold=1e-6,radius=prev.RADIUS))

if __name__=='__main__':
    main()
