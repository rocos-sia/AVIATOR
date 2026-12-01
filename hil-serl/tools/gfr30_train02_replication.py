"""Replicate the train_02 first-action contrast with held-back noise and earlier snapshots."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "outputs/gfr30_train02_replication"
SOURCE = ROOT / "outputs/gfr_critic_repair_baseline_gpu_20261127/regression_train_02__traj_0000.json"
CHECKPOINT = ROOT / "outputs/gfr_sac_demo_paired_gpu_20261126/bc/sac_060000.pt"
OFFSETS = [0, 1, 5, 10]
SEEDS = list(range(3001, 3007))
ACTIONS = {"A": [1., -1.], "B": [1., .75]}
THRESHOLDS = {"proposal_l2": .01, "mean_l2": .01, "joint_rad": .0001,
              "clearance_m": .00001, "speed_rad_s": .01}

def save(path, data):
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(data, indent=2, allow_nan=False))
    tmp.replace(path)

def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()

def worker(offset):
    import numpy as np
    from tools.gfr15_critic_alignment import FrozenSAC, GAMMA, unpack_state, make_env, install_guards
    from tools.gfr3_demo_transitions import pack_state
    from tools.gfr7_n0i_feasibility import assess
    from tools.gfr1_remount_evaluate import audit_motion
    from tools.audit_static_collision import CollisionChecker

    install_guards()
    job = json.loads(SOURCE.read_text())
    row = job['tail'][-1-offset]
    folder = OUT / f"minus_{offset:02}"
    folder.mkdir(exist_ok=True)
    env = make_env(job['record'])
    auditor = CollisionChecker(job['record']['true_model'])
    net = FrozenSAC(CHECKPOINT)
    try:
        def restore():
            o = unpack_state(env, row['state'])
            np.testing.assert_array_equal(pack_state(env),row['state'])
            return o
        obs = restore()
        if offset == 0:
            np.testing.assert_allclose(job['observation'],obs,rtol=0,atol=1e-6)
        # Replay the archived 120k proposal for one step to validate each snapshot.
        env.step(np.asarray(row['action'], np.float32))
        assert env._last_direct_accepted == row['accepted']
        if offset:
            np.testing.assert_allclose(pack_state(env),job['tail'][-offset]['state'],rtol=0,atol=1e-9)
        q = net.values(restore(),list(ACTIONS.values()))
        checks = {k:assess(env,a) for k,a in ACTIONS.items()}
        save(folder/'anchor.json',dict(step=row['step'],state=row['state'],q=q.tolist(),
            initial_check={k:dict(feasible=v['feasible'],score=v['score'],reasons=v['reasons']) for k,v in checks.items()}))
        budget = int(np.ceil((len(env._traj['x'])-1-env._u)*env.traj_dt/env.dt))+2
        for seed in SEEDS:
            for name,first in ACTIONS.items():
                obs = restore()
                rng = np.random.default_rng(seed)
                traces = []
                target = plain = 0.
                for t in range(budget):
                    if t:
                        mean,_ = net.act(obs)
                        action,lp = net.act(obs,rng.normal(size=2))
                    else:
                        mean = np.zeros(2)  # masked for the forced first decision
                        action,lp = np.array(first,np.float32),0.
                    x,q0 = env._x.copy(),env._q.copy()
                    obs,reward,done,truncated,info = env.step(action)
                    c = env._last_direct_candidate
                    passed = bool(env._last_direct_accepted)
                    assert not any(info[k] for k in ('projection_calls','recovery_calls','governor_calls','fallback_steps'))
                    if passed:
                        assert not audit_motion(env,auditor,x,q0)['violations']
                    if t == 0:
                        assert passed == checks[name]['feasible']
                    cq = np.asarray(c['q_next'])
                    per_joint = np.minimum(cq-env.lookup.joint_lower.ravel(),env.lookup.joint_upper.ravel()-cq)
                    traces.append(np.r_[action,mean,c['joint_limit_margin_rad'],c['d_actual_m']-env.d_safe,
                        env.qdot_max-c['qdot_max_rad_s'],c['d_endpoint_m']-env.d_safe,
                        passed,c['endpoint_contact'] or c['swept_contact'],per_joint.argmin(),env._u,cq])
                    plain += GAMMA**t*(reward/100.)
                    target += GAMMA**t*(reward/100.-net.alpha*lp)
                    if done or truncated:
                        assert done and not truncated and info['termination'] in ('direct_rejected','end')
                        break
                else:
                    raise RuntimeError('trajectory ended without terminal label')
                base = f"{name}_{seed}"
                np.savez_compressed(folder/(base+'.npz'),trace=np.stack(traces))
                save(folder/(base+'.json'),dict(completed=info['termination']=='end',accepted=t+int(passed),
                     reason=info['termination'],soft_return=target,discounted_reward=plain))
            print(offset,seed,'complete',flush=True)
        assert net.unchanged()
    finally:
        env.close()

def main():
    args = argparse.ArgumentParser()
    args.add_argument('--offset',type=int,choices=OFFSETS)
    offset = args.parse_args().offset
    if offset is not None:
        worker(offset)
        return
    OUT.mkdir(exist_ok=False)
    sources = [SOURCE,CHECKPOINT,Path(__file__)]
    hashes = {str(p):digest(p) for p in sources}
    save(OUT/'protocol.json',dict(offsets=OFFSETS,seeds=SEEDS,actions=ACTIONS,source_hashes=hashes,
        thresholds=THRESHOLDS,trace_columns=['a0','a1','mean0','mean1','joint_rad','clearance_m',
        'speed_rad_s','endpoint_clearance_m','direct_accept','contact','nearest_joint_index','u','q_next[0:14]'],
        rule='All offsets retained including first-step rejection. Same noise stream within each pair. '
             'Step 1 = prescribed first proposal. Report first material difference in paired traces over common prefix. '
             'Descriptive thresholds are in native units, not checker tolerances. Replication at anchor requires B > A in completion and mean soft return; '
             'report each earlier offset independently. These are correlated development states, not final held-out tests.'))
    def launch(k):
        subprocess.run([sys.executable,__file__,'--offset',str(k)],check=True)
    with ThreadPoolExecutor(max_workers=2) as pool:
        list(pool.map(launch,OFFSETS))
    assert hashes=={str(p):digest(p) for p in sources}
    save(OUT/'status.json',dict(completed=True,rollouts=48,actor_updates=0,critic_updates=0,source_hashes_verified=True))

if __name__=='__main__':
    main()
