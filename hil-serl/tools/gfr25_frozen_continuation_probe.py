"""Check ONE next frozen-Actor proposal after accepted boundary transitions.

This does not estimate a full return and performs no learning.
"""
import argparse
import json
from pathlib import Path
import numpy as np

ROOT=Path(__file__).resolve().parents[2]
OUT=ROOT/'outputs/gfr_boundary_critic_mechanism_audit_20261128'
RUN=ROOT/'outputs/gfr_native_critic_boundary_coverage_20261128'

def main():
    parser=argparse.ArgumentParser();parser.add_argument('phase',choices=['sample','check']);args=parser.parse_args()
    with np.load(RUN/'augmentation.npz') as d:new={k:d[k] for k in d.files}
    ids=np.flatnonzero(new['terminals'][:,0]==0)
    if args.phase=='sample':
        import jax
        from flax import serialization
        from tools.gfr21_native_hilserl_critic import create,parameter_digest,KEYS
        from tools.gfr25_frozen_mechanisms import target_once,pack
        assert all(d.platform=='gpu' for d in jax.devices());assert not (OUT/'future_actions.npz').exists()
        agent=create();agent=agent.replace(state=serialization.from_bytes(agent.state,(RUN/'seed_2111/old_data/state_010000.msgpack').read_bytes()))
        before=parameter_digest(agent.state)
        b=new['buckets'][ids];buckets=set(b);w=np.array([1/len(buckets)/np.sum(b==x) for x in b])
        batch,_,n=pack({k:new[k][ids] for k in KEYS},w)
        actions=[]
        for noise in range(4):
            _,_,a=target_once(agent,batch,jax.random.PRNGKey(25000+noise));actions.append(np.asarray(a)[:n])
        assert parameter_digest(agent.state)==before
        np.savez_compressed(OUT/'future_actions.npz',actions=np.stack(actions),augmentation_indices=ids,weights=w)
        print('frozen CUDA proposals',4*len(ids),flush=True)
    else:
        from tools.gfr2_teacher import make_env
        from tools.gfr15_critic_alignment import exact_step
        from tools.gfr1_train_direct_only import install_guards
        assert not (OUT/'continuation_probe.json').exists();install_guards()
        with np.load(OUT/'future_actions.npz') as d:a=d['actions'];w=d['weights'];np.testing.assert_array_equal(ids,d['augmentation_indices'])
        meta=json.loads((RUN/'augmentation_metadata.json').read_text())
        wanted={meta[i]['proposal'] for i in ids};sources={}
        log=ROOT/'outputs/gfr_teacher_feedback_parallel_100k_gpu_20261128/teacher_run/seed_11/dynamic_teacher/worker_0.jsonl'
        for line in log.open():
            r=json.loads(line)
            if r['event']=='transition' and r['proposal'] in wanted:sources[r['proposal']]=r
        records={r['case']:r for r in json.loads((ROOT/'outputs/gfr_shared_distill_gpu_20261126/dataset/train.json').read_text())['records']}
        env=None;case=None;results=[]
        for k,i in enumerate(ids):
            m=meta[i];r=sources[m['proposal']]
            if case!=m['case']:
                if env is not None:env.close()
                case=m['case'];env=make_env(records[case])
            accepted=exact_step(env,r['state'],new['actions'][i]);assert accepted['feasible'] and not accepted['terminal']
            np.testing.assert_allclose(accepted['next_observation'],new['next_observations'][i],atol=1e-6,rtol=0)
            follow=[]
            for noise in range(4):
                result=exact_step(env,accepted['next_state'],a[noise,k]);follow.append(bool(result['feasible']))
            results.append(dict(index=int(i),case=case,progress=float(new['next_observations'][i,39]),
                weight=float(w[k]),next_step_direct_accept=follow))
        if env is not None:env.close()
        rate=sum(r['weight']*np.mean(np.logical_not(r['next_step_direct_accept'])) for r in results)
        out=dict(actor_updates=0,critic_updates=0,rows=results,proposals=4*len(ids),weighted_next_step_reject_fraction=float(rate),
            raw_next_step_reject_fraction=float(np.mean([not v for r in results for v in r['next_step_direct_accept']])),
            caveat='4 fixed stochastic samples per accepted transition, one-step followup only. Frozen randomly initialized native Actor, not teacher continuation; not a Monte Carlo return calibration or success-rate test.')
        (OUT/'continuation_probe.json').write_text(json.dumps(out,indent=2)+'\n');print('weighted next rejection',rate,flush=True)

if __name__=='__main__':main()
