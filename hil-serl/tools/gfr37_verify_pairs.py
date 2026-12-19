"""Replay the sealed primary and secondary pairs, extend both to 192 without changing selection."""
import argparse
import numpy as np
import torch
from tools.gfr37_blind_branches import (OUT,Case,H,actor_only,read,dump,require_memory_limit,
    install_guards,Path,unpack_state,single_step,fingerprint,sha)

@torch.inference_mode()
def run(seed,shard):
    require_memory_limit();install_guards();torch.set_num_threads(1)
    manifest=read(OUT/'protocol.json')['cases'];key=sha(OUT/'lock.json')
    selected=read(OUT/'lock.json')['selected']
    actor=actor_only(seed);before=fingerprint(actor)
    details=[]
    for rec in manifest[shard::4]:
        pairs=[r for r in selected if r['case']==rec['case'] and r['seed']==seed]
        if not pairs:continue
        case=Case(read(Path(rec['archive']).with_suffix('.json'))['record'],actor)
        try:
            for r in pairs:
                s=np.array(r['state']); cap=r['cap']; branches=[]
                for orig in r['actions']:
                    obs=unpack_state(case.env,s)
                    ret=0.;good=0;stop='cap';reason=None
                    for t in range(1,H+1):
                        a=case.action(obs) if t>1 else np.array(orig['action'],np.float32)
                        obs,reward,done,info,ok=single_step(case.env,case.geo,a)
                        ret+=reward*.999**(t-1);good+=int(ok)
                        if done:
                            stop=info['termination']
                        if t==min(orig['steps'],cap):
                            assert good==orig['accepted'] and stop==orig['stop'] and abs(ret-orig['ret'])<1e-5, (t,orig,ret)
                        if done:
                            if not ok:
                                c=case.env._last_direct_candidate
                                q=c['q_next'];lo=q-case.env.lookup.joint_lower.ravel();hi=case.env.lookup.joint_upper.ravel()-q
                                reason=dict(code=c.get('reason'),wall_mm=(c['d_actual_m']-case.env.d_safe)*1000,
                                    joint_mrad=np.minimum(lo,hi).min()*1000,axis=int(np.argmin(np.r_[lo,hi])),
                                    peak_speed=c['qdot_max_rad_s'])
                            break
                    branches.append(dict(steps=t,accepted=good,stop=stop,ret=ret,reason=reason))
                k=r['winner']
                assert branches[k]['accepted']>branches[1-k]['accepted']
                details.append(dict(seed=seed,case=rec['case'],group=r['group'],branches=branches,
                                   kept_to_192=branches[k]['stop'] in ('cap','end'),
                                   return_gap=branches[k]['ret']-branches[1-k]['ret']))
        finally:case.env.close()
    assert sha(OUT/'lock.json')==key and fingerprint(actor)==before
    dump(OUT/f'extended_{seed}_{shard}.json',dict(verified=details,lock_sha=key))

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('seed',type=int);p.add_argument('shard',type=int)
    args=p.parse_args();run(args.seed,args.shard)
