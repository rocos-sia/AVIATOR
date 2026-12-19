"""Supplementary outcome-only search for close first actions on opposite sides of a continuation boundary."""
from itertools import combinations
import argparse
import numpy as np
import torch
from tools.gfr37_blind_branches import (OUT,Case,qualified,actor_only,read,dump,require_memory_limit,install_guards,
                                        unpack_state,feature,Path,fingerprint,sha)
CAP=48

def refine(case,state):
    obs=unpack_state(case.env,state)
    base=case.action(obs)
    cache={}
    def branch(a):
        a=np.clip(a,-1,1).astype(np.float32)
        if a.tobytes() not in cache:
            cache[a.tobytes()]=case.rollout(state,a,CAP)[0]
        return cache[a.tobytes()]
    # Increasing radii include all directions around the original action before broad proposals.
    branch(base)
    grid=np.array([(x,y) for x in (-1,0,1) for y in (-1,0,1) if x or y],float)
    grid/=np.linalg.norm(grid,axis=1,keepdims=True)
    def brackets():
        result=[]
        for x,y in combinations(cache.values(),2):
            tag=qualified(x,y)
            if tag is None:continue
            a,b=np.asarray(x['action']),np.asarray(y['action'])
            result.append((np.linalg.norm(a-b),max(np.linalg.norm(a-base),np.linalg.norm(b-base)),x,y,tag))
        return sorted(result,key=lambda t:(t[0],t[1]))
    for radius in (.1,.45,1.25):
        for v in grid:branch(base+radius*v)
        pairs=brackets()
        if pairs:break
    for _ in range(9):
        pairs=brackets()
        if not pairs:break
        dist,origin,x,y,tag=pairs[0]
        if dist<=.100001:
            return dict(state=state.tolist(),feat=feature(obs,case.geo,case.length).tolist(),
                        step=int(round(state[0]*case.env.traj_dt/case.env.dt))+1,
                        branches=[x,y],selected=dict(index=1,**tag),distance=dist,actor_radius=origin,
                        tested=len(cache),stage='refined',cap=CAP)
        midpoint=(np.array(x['action'])+np.array(y['action']))/2
        total=len(cache);branch(midpoint)
        if len(cache)==total:break
    return dict(tested=len(cache))

@torch.inference_mode()
def run(seed,shard):
    require_memory_limit();install_guards();torch.set_num_threads(1)
    actor=actor_only(seed);before=fingerprint(actor)
    for rec in read(OUT/'protocol.json')['cases'][shard::4]:
        stem=f"{seed}_{rec['case'].replace('/','__')}"
        file=OUT/('refined_'+stem+'.json')
        if file.exists():continue
        d=read(OUT/(stem+'.json'))
        if any(p['selected'] for p in d['probes']):
            dump(file,dict(skipped='primary_already_qualified',case=rec['case'],seed=seed));continue
        def rank(p):
            b=p['branches'];dur=[v['accepted'] for v in b if v['accepted']>=1]
            spread=max(dur)-min(dur) if len(dur)>=2 else 0
            return (-spread, p['stage']!='archive', abs(b[0]['accepted']-8),p['step'])
        ordered=sorted(d['probes'],key=rank)
        case=Case(read(Path(rec['archive']).with_suffix('.json'))['record'],actor)
        total=0;obs_steps=[];success=None
        try:
            for p in ordered:
                if p['step'] in obs_steps:continue
                obs_steps.append(p['step'])
                result=refine(case,np.array(p['state']))
                total+=result['tested']
                if 'selected' in result:
                    success=result
                    break
                if len(obs_steps)>=3:break
            assert before==fingerprint(actor)
            dump(file,dict(case=rec['case'],seed=seed,pair=success,tested=total,probed_steps=obs_steps))
        finally:case.env.close()
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('seed',type=int);p.add_argument('shard',type=int)
    args=p.parse_args();run(args.seed,args.shard)
