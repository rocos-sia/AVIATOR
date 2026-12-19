"""Collect independent, audited teacher branches selected by R2 geometry only."""
from pathlib import Path
import itertools
import numpy as np
from tools.gfr2_teacher import make_env, choose_teacher, use_projector, CollisionChecker, dump, sha
from tools.gfr3_demo_transitions import unpack_state, pack_state
from tools.gfr11_critic_repair import single_step
from tools.gfr27_seed_pair import feature, LocalGeometry
from tools.gfr28_checkpoint_regression import read

OUT = Path('outputs/gfr35_event_transfer_20261201')


def qualifies(m):
    d = np.diff(m)
    return np.all(d[:3] < 0) and m[0]-m[3] >= 10 and 0 <= m[3] <= 5 and d[3] >= .2


def collect():
    OUT.mkdir(exist_ok=True, parents=True)
    cases = sorted(p for folder in Path('outputs').glob('gfr_braking_collection*') for p in folder.glob('train_*__traj_*.npz'))
    used_inst, used_traj, events = set(), set(), []
    for p in cases:
        inst, traj = p.stem.split('__')
        if inst in used_inst | {'train_02'} or traj in used_traj | {'traj_0000'}:
            continue
        with np.load(p) as z:
            m = z['r2_margin_mrad'][:1+int(z['accepted'].sum())]
            choices = np.flatnonzero((m >= 17) & (m <= 35))[::5][:5]
            if not len(choices):
                continue
            states = z['states'][choices]
        rec = read(p.with_suffix('.json'))['record']
        assert Path(rec['trajectory_path']).parent.name == 'rl_train'
        env = make_env(rec)
        audit = CollisionChecker(rec['true_model'])
        try:
            for start, snapshot in zip(choices,states):
                obs = unpack_state(env,snapshot)
                direction = np.sign(obs[64:92].reshape(14,2)[8])
                for amp in (1., .9, .8):
                    unpack_state(env,snapshot)
                    a = (amp * direction).astype(np.float32)
                    obs,_,done,_,ok = single_step(env,audit,a)
                    if not ok or done:
                        continue
                    observations, actions, history = [obs], [], [pack_state(env)]
                    for frame in range(15):
                        cycle = int(round(env._u*env.traj_dt/env.dt))
                        with use_projector('combined'):
                            act,_ = choose_teacher(env, cycle)
                        if act is None:
                            break
                        obs,_,done,_,ok = single_step(env,audit,act)
                        if not ok:
                            break
                        observations.append(obs); actions.append(act); history.append(pack_state(env))
                        if len(history)>=5:
                            margins = np.array([1000*(env.lookup.joint_upper.ravel()[8]-s[11]) for s in history[-5:]])
                            if qualifies(margins):
                                geo = LocalGeometry(rec['true_model'])
                                length = 2*(len(env._traj['x'])-1)
                                file = OUT/f'event_{len(events)+1}.npz'
                                np.savez_compressed(file,features=np.stack([feature(o,geo,length) for o in observations[-5:]]),
                                    states=np.array(history),actions=np.array(actions),setup_action=a,setup_state=snapshot)
                                events.append(dict(case=rec['case'],source=str(p),source_sha=sha(p),feature_sha=sha(file),
                                    setup_step=int(start),steps=[cycle-2,cycle+2],mrad=margins.tolist(),file=str(file),
                                    trajectory_sha=sha(rec['trajectory_path']),model_sha=sha(rec['true_model'])))
                                used_inst.add(inst); used_traj.add(traj)
                                dump(OUT/'events.json',events)
                                print(events[-1],flush=True)
                                break
                        if done:
                            break
                    if inst in used_inst:
                        break
                if inst in used_inst:
                    break
        finally:
            env.close()
        if len(events)==3:
            break
    assert len(events)==3,events


if __name__ == '__main__':
    collect()
