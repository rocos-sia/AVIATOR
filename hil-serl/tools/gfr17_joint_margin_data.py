"""Replay frozen action sweeps for signed joint margins and audit new probes."""
import argparse
import gc
import json
import multiprocessing as mp
from pathlib import Path

import numpy as np

from tools.audit_static_collision import CollisionChecker
from tools.gfr1_remount_evaluate import dump, sha
from tools.gfr1_train_direct_only import install_guards
from tools.gfr2_teacher import make_env
from tools.gfr3_demo_transitions import unpack_state
from tools.gfr4_common import require_memory_limit
from tools.gfr11_critic_repair import single_step
from tools.gfr14_prepare_critic_data import read_npz

SPLITS = ('fit', 'fresh_test', 'fresh_development')
JOINT_LIMIT = -1e-9


def records(a):
    paths = [a.source/'dataset'/f'{s}.json' for s in ('train', 'development')]
    originals = [r for p in paths for r in json.loads(p.read_text())['records']]
    extra = json.loads((a.coverage/'new_records.json').read_text())
    return {row['case']:row for row in originals+extra}


def linear_joint_model(env, state):
    unpack_state(env, state)
    _, basis, he, hx, _ = env._lift(env._x, env._q, env._path_state(env._u)[1], env._previous_n)
    q = env._q + env.dt*(he+hx)
    motion = basis*env.dt*env.r_max
    intercept = np.r_[q-env.lookup.joint_lower.ravel(), env.lookup.joint_upper.ravel()-q]
    return np.column_stack((intercept, np.concatenate((motion,-motion))))


def replay_job(job):
    record, groups = job
    install_guards()
    env = make_env(record)
    audit = CollisionChecker(record['true_model'])
    result = []
    try:
        for spec in groups:
            state = spec['state']
            obs = unpack_state(env, state)
            np.testing.assert_allclose(obs, spec['obs'], atol=1e-5, rtol=0)
            coeff = linear_joint_model(env, state)
            rows = []
            for action in spec['actions']:
                unpack_state(env, state)
                _, _, _, _, passed = single_step(env, audit, action)
                candidate = env._last_direct_candidate
                joint = candidate['joint_limit_margin_rad']
                clearance = candidate['d_actual_m'] < env.d_safe-JOINT_EPS or candidate['endpoint_contact'] or candidate['swept_contact']
                speed = candidate['qdot_max_rad_s'] > env.qdot_max+2e-5
                assert passed == (joint>=JOINT_LIMIT and not clearance and not speed)
                rows.append([joint, float(passed), float(clearance), float(speed)])
            data = np.asarray(rows)
            if 'expected' in spec:
                np.testing.assert_array_equal(data[:,1],spec['expected'])
            result.append((spec['split'], spec['index'], coeff, data))
        return result
    finally:
        env.close()
        del env, audit
        gc.collect()


JOINT_EPS = 1e-9


def collect(a):
    require_memory_limit()
    a.output.mkdir(parents=True,exist_ok=False)
    r = records(a)
    paths = {name:a.repair/'data'/f'{name}.npz' for name in SPLITS}
    frozen = {str(p):sha(p) for p in paths.values()}
    datasets = {name:read_npz(path) for name,path in paths.items()}
    group_meta = {
        'fit':json.loads((a.repair/'data/fit_groups.json').read_text()),
        'fresh_test':[g for g in json.loads((a.coverage/'data/groups.json').read_text()) if g['split']=='fresh_test'],
        'fresh_development':json.loads((a.repair/'data/development_groups.json').read_text()),
    }
    jobs = {}
    snapshots = {}
    probes = []
    for name, data in datasets.items():
        groups = group_meta[name]
        for g in groups:
            case = g['case']; frame = g['frame']
            key = (name, case)
            if key not in snapshots:
                filename = case.replace('/','__')+'.npz'
                if name=='fresh_development':
                    path = a.repair/'baseline'/filename
                elif name=='fit' and (a.artifacts/'demonstrations'/filename).is_file():
                    path = a.artifacts/'demonstrations'/filename
                else:
                    path = a.coverage/'teacher'/filename
                snapshots[key] = read_npz(path, ('states','actions'))
                frozen[str(path)] = sha(path)
            snap = snapshots[key]
            ix = np.flatnonzero(data['group']==g['id'])
            assert ix.size and np.all(data['observations'][ix]==data['observations'][ix[0]])
            spec = dict(split=name,index=ix,state=snap['states'][frame],obs=data['observations'][ix[0]],
                        expected=data['feasible'][ix], actions=data['actions'][ix])
            jobs.setdefault(case,[]).append(spec)
            if name=='fresh_development':
                pidx = len(probes)
                proposed = snap['actions'][frame]
                probes.append(dict(case=case,frame=frame,group=g['id'],index=pidx,is_last=frame==len(snap['actions'])-1))
                jobs[case].append(dict(spec,split='probe',index=np.array([pidx]),actions=proposed[None],
                    expected=np.array([frame!=len(snap['actions'])-1],np.float32)))
    frozen[str(Path(__file__))] = sha(__file__)
    for p in (a.repair/'data/fit_groups.json', a.repair/'data/development_groups.json',
              a.coverage/'data/groups.json', a.coverage/'new_records.json',
              a.source/'dataset/train.json', a.source/'dataset/development.json'):
        frozen[str(p)] = sha(p)
    assert len(probes)==16
    probe_specs = sorted([s for specs in jobs.values() for s in specs if s['split']=='probe'],
                         key=lambda s:s['index'][0])
    datasets['probe'] = dict(observations=np.stack([p['obs'] for p in probe_specs]),
                             actions=np.concatenate([p['actions'] for p in probe_specs]),
                             states=np.stack([p['state'] for p in probe_specs]))
    dump(a.output/'data_protocol.json',dict(frozen_inputs=frozen, training_split='fit',
        evaluation_only=['fresh_test','fresh_development','probe'],
        direct_replay=True, joint_violation_below_rad=JOINT_LIMIT,
        first_order_reference='Current-state lift with no post-action data'))
    out = {name:np.full((len(d['actions']),4),np.nan) for name,d in datasets.items()}
    coeff = {name:np.empty((len(d['actions']),28,3)) for name,d in datasets.items()}
    ncases = 0
    with mp.get_context('spawn').Pool(a.workers,maxtasksperchild=1) as pool:
        for result in pool.imap_unordered(replay_job,((r[c],g) for c,g in jobs.items()),chunksize=1):
            for name, idx, lm, info in result:
                out[name][idx] = info
                coeff[name][idx] = lm
            ncases += 1
            row = dict(phase='replaying',cases_done=ncases,total_cases=len(jobs),actions_done=sum(int(np.isfinite(v[:,0]).sum()) for v in out.values()))
            dump(a.output/'status.json',row)
            print(json.dumps(row),flush=True)
    assert all(sha(p)==h for p,h in frozen.items())
    for name, values in out.items():
        assert np.isfinite(values).all()
        np.savez_compressed(a.output/f'{name}.npz', **datasets[name], joint_margin=values[:,0],
            clearance_violation=values[:,2].astype(bool), speed_violation=values[:,3].astype(bool),
            accepted=values[:,1].astype(bool), linear=coeff[name])
    dump(a.output/'probe_metadata.json',probes)
    dump(a.output/'status.json',dict(phase='ready',cases_done=ncases,counts={k:len(v) for k,v in out.items()}))


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('source','artifacts','coverage','repair','output'):
        parser.add_argument('--'+name,type=Path,required=True)
    parser.add_argument('--workers',type=int,default=3)
    collect(parser.parse_args())
