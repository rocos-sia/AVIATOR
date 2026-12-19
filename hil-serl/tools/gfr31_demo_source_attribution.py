"""Attribute frozen imitation gradients by source using matched saved replay batches."""
from pathlib import Path
import numpy as np
import torch
from tools import gfr30_segment_gradient as segments
from tools.gfr30_segment_gradient import prev, fingerprint, read, inputs, dump, sha

OUT = Path('outputs/gfr31_demo_sources_20261201')
NAMES = ('teacher','recovery','braking','live')
COUNTS = (80,16,16,16)
SAMPLERS = ('original','all_segments')
TARGETS = {(11,'development_00/traj_0040'), (23,'development_02/traj_0001'), (23,'development_02/traj_0040')}


def terms(actor, critics, alpha, data, source, indices, sampler, seed, rep):
    sx,sa,tx,ta,ox = data
    torch.manual_seed(271828+seed+rep*10000)
    params = tuple(actor.parameters())
    result = []
    expected = np.repeat(np.arange(3), COUNTS[:3])
    for static,live,student in zip(*(indices[f'{sampler}_{k}'] for k in ('static','live','student'))):
        np.testing.assert_array_equal(source[static], expected)
        dx = torch.cat((sx[static],tx[live]))
        da = torch.cat((sa[static],ta[live]))
        x = torch.cat((dx,ox[student]))
        sampled,logp = actor.sample(x[:,:128])
        q = prev.flat_grad(prev.qvalue(critics,x,sampled).mean(), params, True)
        h = prev.flat_grad(-alpha*logp.mean(), params)
        errors = (actor(dx[:,:128])-da).square().mean(dim=1)
        pieces = errors.split(COUNTS)
        # The original MSE averages over all 128 actions and both action coordinates.
        bc = [prev.flat_grad(-part.sum()/len(errors), params, i<3) for i,part in enumerate(pieces)]
        result.append(torch.stack([q,h,*bc]))
    assert len(result)==prev.BATCHES
    return torch.stack(result)


def build_vectors(terms_by_mode):
    vectors = {}
    def clip(g):
        return (1./(g.norm(dim=-1,keepdim=True)+1e-6)).clamp(max=1.)
    def average(g):
        return g.double().mean(dim=0).float()
    for mode, mat in terms_by_mode.items():
        sac = mat[:,:2].sum(dim=1)
        all_bc = mat[:,2:].sum(dim=1)
        total = sac + all_bc
        def add(key, raw):
            vectors[mode+'/'+key] = average(raw*clip(raw))
        add('full',total)
        add('sac',sac)
        common = clip(total)
        for j,name in enumerate(('q','entropy')+NAMES):
            vectors[mode+'/part_'+name] = average(mat[:,j]*common)
        for j,name in enumerate(NAMES):
            component = mat[:,j+2]
            add('only_'+name,sac+component)
            add('drop_'+name,total-component)
            if mode=='all_segments':
                add('half_'+name,total-.5*component)
                add('resample_'+name,total-component+terms_by_mode['original'][:,j+2])
        if mode=='all_segments':
            orig = terms_by_mode['original']
            add('resample_all_bc',sac+orig[:,2:].sum(dim=1))
            add('original_sac',orig[:,:2].sum(dim=1)+all_bc)
    return list(vectors),torch.stack(list(vectors.values()))


def evaluate(job,actor,gradients):
    seed,_,rec,_,_=job
    stem=f"s{seed}__{rec['case'].replace('/','__')}"
    prior=read(segments.OUT/(stem+'.json'))
    diagnostic=read(prev.OUT/(stem+'.json'))
    env=prev.make_env(rec)
    geo=prev.LocalGeometry(rec['true_model'])
    rows=[]
    try:
        with np.load(prev.REPLAY/(stem+'.npz')) as z:
            states, features, actions, passed=[z[k] for k in ('states','features','actions','passed')]
        for r,baseline in zip(prior['rows'],diagnostic['rows']):
            i=r['step']-1
            assert baseline['step']==i+1 and passed[i].all()
            state=states[i]
            obs=prev.unpack_state(env,state)
            np.testing.assert_allclose(obs,features[i,:128],atol=1e-6,rtol=0)
            a=actions[i,1]
            ok,base=prev.physics(env,state,geo,a,prior['constraint'])
            assert ok and abs(base-r['base_margin'])<1e-7
            result={}
            for rep,(names,mat) in enumerate(gradients):
                values=dict(zip(names,prev.projected_grads(actor,obs,mat)))
                sample={}
                for mode in SAMPLERS:
                    ref=r['outcomes'][f'{rep}_{mode}']
                    bc=sum(values[mode+'/part_'+s] for s in NAMES)
                    for v,k in [(bc,'bc'), (values[mode+'/part_q'],'q'), (values[mode+'/part_entropy'],'entropy'), (values[mode+'/full'],'vector')]:
                        np.testing.assert_allclose(v,ref[k],rtol=4e-4,atol=2e-5)
                for name,v in values.items():
                    mode,kind=name.split('/')
                    # These vectors are additive before normalization. Use the same scale for every signed contribution.
                    linear=float(np.dot(v,baseline['physical_gradient'])*prev.RADIUS/np.linalg.norm(values[mode+'/full']))
                    measure=dict(vector=v.tolist(),linear_contribution=linear)
                    if kind not in ('part_q','part_entropy'):
                        ok,m=prev.physics(env,state,geo,prev.moved(a,v),prior['constraint'])
                        gain=float(m-base)
                        measure.update(gain=gain,passed=ok,good=bool(ok and gain>1e-6))
                        if kind=='full':
                            ref=r['outcomes'][f'{rep}_{mode}']
                            assert measure['good']==ref['good'] and abs(gain-ref['gain'])<2e-5
                    sample[name]=measure
                result[str(rep)]=sample
            rows.append(dict(step=i+1,base_margin=base,results=result))
        dump(OUT/(stem+'.json'),dict(seed=seed,case=rec['case'],constraint=prior['constraint'],rows=rows))
        print(stem,flush=True)
    finally:
        env.close()


def main():
    prev.require_memory_limit()
    prev.install_guards()
    torch.set_num_threads(1)
    OUT.mkdir(exist_ok=True,parents=True)
    hashes={}
    for seed in (11,23):
        actor,critics,alpha=prev.networks(seed)
        initial=[fingerprint(actor),fingerprint(critics)]
        data,source,_,_=segments.prepare(seed)
        gradients=[]
        for rep in segments.REPEATS:
            path=segments.OUT/f'indices_{seed}_{rep}.npz'
            hashes[str(path)]=sha(path)
            with np.load(path) as ids:
                mats={mode:terms(actor,critics,alpha,data,source,ids,mode,seed,rep) for mode in SAMPLERS}
            gradients.append(build_vectors(mats))
            del mats
        for job in inputs():
            if (job[0],job[2]['case']) in TARGETS and job[0]==seed:
                evaluate(job,actor,gradients)
        assert initial==[fingerprint(actor),fingerprint(critics)]
        hashes[f'seed_{seed}_actor_critic']=initial
        del gradients,data
    dump(OUT/'complete.json',dict(hash=sha(__file__),inputs=hashes,actor_updates=0,critic_updates=0,
         repeats=3,batches=64,source_counts=COUNTS,device=torch.cuda.get_device_name()))

if __name__=='__main__':
    main()
