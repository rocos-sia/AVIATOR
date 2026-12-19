"""Validate training-split provenance and local R2 sensitivity against the simulator."""
import hashlib
from pathlib import Path
import numpy as np
from tools.gfr35_collect_events import OUT, read, sha, dump, unpack_state, make_env
from tools.gfr34_segment_swap import OUT as DISCOVERY

def command(path):
    with np.load(path) as f:
        return hashlib.sha256(np.ascontiguousarray(f['x']).tobytes()).hexdigest()

def main():
    events=read(OUT/'events.json')
    dataset=Path('/home/sun/Documents/GitHub/AVIATOR/outputs/gfr_shared_distill_gpu_20261126/dataset')
    protected=read(dataset/'heldout.json')['records']+read(Path('outputs/gfr_recovery_imitation_gpu_20261130/records.json'))
    cmds={command(r['trajectory_path']) for r in protected}
    models={sha(r['true_model']) for r in protected}
    rows=read(OUT/'channels.json')['rows']
    ranked=read(DISCOVERY/'ranked.json')[:3]
    offsets={r['batch']:r['after']['from_step']-1577 for r in ranked}
    checks=[]
    for j,e in enumerate(events,1):
        rec=read(Path(e['source']).with_suffix('.json'))['record']
        assert command(rec['trajectory_path']) not in cmds and sha(rec['true_model']) not in models
        env=make_env(rec)
        try:
            with np.load(e['file']) as z:
                states=z['states'][-5:]
                np.testing.assert_allclose(z['features'][:,122]*np.pi*1000,e['mrad'],atol=.00002)
            diff=[]
            for r in rows:
                if r['donor']!=f'e{j}':
                    continue
                for k,(a,expected) in enumerate(zip(r['actions'],r['physical'])):
                    unpack_state(env,states[offsets[r['batch']]+k])
                    ans=[]
                    for dx in np.eye(2)*.0001:
                        q=[]
                        for action in [np.array(a)-dx,np.array(a)+dx]:
                            result,_=env._candidate(env._x,env._q,env._path_state(env._u)[1],action*env.r_max,
                                                     1.,env._previous_n,structured=False)
                            q.append(result['q_next'][8])
                        ans.append(-1000*(q[1]-q[0])/.0002)
                    diff.append(np.abs(np.array(ans)-expected))
            checks.append(dict(case=e['case'],checked=len(diff),max_error_mrad_per_unit=float(np.max(diff)),
                               median_error_mrad_per_unit=float(np.median(diff))))
        finally:
            env.close()
    dump(OUT/'physics_validation.json',dict(checks=checks,protected_records=len(protected),
                                          data_and_model_disjoint=True))
if __name__=='__main__':
    main()
