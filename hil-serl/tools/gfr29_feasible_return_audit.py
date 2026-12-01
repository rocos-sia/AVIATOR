"""Paired DirectOnly suffix rollouts at archived 60k-success / 120k-failure states."""
import json
import os
from pathlib import Path
import subprocess
import multiprocessing
from concurrent.futures import ProcessPoolExecutor

import numpy as np
from tools.gfr15_critic_alignment import FrozenSAC, GAMMA, unpack_state, make_env, install_guards
from tools.gfr28_boundary_features import coefficients
from tools.gfr1_remount_evaluate import ROOT, audit_motion, sha
from tools.audit_static_collision import CollisionChecker
from tools.gfr7_n0i_feasibility import assess

out = ROOT / 'outputs/gfr29_feasible_return_audit'
source = ROOT / 'outputs/gfr_critic_repair_baseline_gpu_20261127'
seeds = (2901, 2902, 2903, 2904)

def write(name, value):
    tmp = out / (name + '.tmp')
    tmp.write_text(json.dumps(value, indent=2, allow_nan=False))
    tmp.replace(out / name)

def call(server, **kwargs):
    server.stdin.write(json.dumps(kwargs) + '\n')
    server.stdin.flush()
    return json.loads(server.stdout.readline())

def candidates(pool):
    valid = [r for r in pool if r['feasible'] and not r['terminal']]
    actions = np.array([r['action'] for r in valid])
    ids = [int(np.argmax([r['score'] for r in valid]))]
    while len(ids) < 4:
        dist = np.linalg.norm(actions[:, None] - actions[ids], axis=2).min(1)
        assert dist.max() > 0
        ids.append(int(dist.argmax()))
    return [valid[i] for i in ids]

def rollout(env, state, first, net, server, seed, auditor):
    obs = unpack_state(env, state)
    rng = np.random.default_rng(seed)
    gamma = GAMMA if net else .97
    budget = int(np.ceil((len(env._traj['x'])-1-env._u)*env.traj_dt/env.dt))+2
    plain = target = 0.
    for t in range(budget):
        entropy = 0.
        if t == 0:
            action = first
        elif net:
            action, lp = net.act(obs, rng.normal(size=2))
            entropy = -net.alpha * lp
        else:
            action = call(server, obs=obs.tolist(), step=t, seed=seed)
        x, q = env._x.copy(), env._q.copy()
        obs, reward, done, truncated, info = env.step(np.asarray(action, np.float32))
        assert info['projection_calls'] == info['recovery_calls'] == info['governor_calls'] == 0
        if env._last_direct_accepted:
            assert not audit_motion(env, auditor, x, q)['violations']
        elif t == 0:
            raise AssertionError('Archived feasible initial action rejected')
        r = float(reward)/100
        plain += gamma**t*r
        target += gamma**t*(r+entropy)
        if done or truncated:
            assert info['termination'] in ('end','direct_rejected') or truncated
            return dict(steps=t+1, accepted=t+int(env._last_direct_accepted), reason=info['termination'],
                        progress=float(env._u/(len(env._traj['x'])-1)), completed=info['termination']=='end',
                        censored=bool(truncated and not done), target=target if done else None, plain=plain if done else None)
    raise RuntimeError('Remaining trajectory budget exhausted before simulator termination')

def run_candidate(task):
    path, policy, checkpoint, i, a = task
    job = json.loads(path.read_text())
    todo = [s for s in seeds if not (out/f"{job['id']}_{policy}_{i}_{s}.json").exists()]
    if not todo:
        return
    install_guards()
    net = FrozenSAC(checkpoint)
    env = make_env(job['record'])
    auditor = CollisionChecker(job['record']['true_model'])
    try:
        for seed in todo:
            run = rollout(env, job['state'], a, net, None, seed, auditor)
            write(f"{job['id']}_{policy}_{i}_{seed}.json",run)
        assert net.unchanged()
    finally:
        env.close()

def main():
    out.mkdir(exist_ok=True)
    install_guards()
    sources = sorted(source.glob('regression_train*.json'))
    assert len(sources) == 3
    ckpts = {s:ROOT/f'outputs/gfr_sac_demo_paired_gpu_20261126/bc/sac_{s:06d}.pt' for s in (60000,120000)}
    models = {str(s):FrozenSAC(p) for s,p in ckpts.items()}
    native_files = sorted((ROOT/'outputs/gfr_critic_feature_margin_ablation_20261128').glob('seed_*/*/state_020000.msgpack'))
    files = [*sources,*ckpts.values(),*native_files]
    hashes = {str(p):sha(p) for p in files}
    native = Path.home()/'.local/share/aviator/envs/hilserl-native-gpu/bin/python'
    opts = dict(env={**os.environ,'JAX_PLATFORMS':'cuda','XLA_PYTHON_CLIENT_PREALLOCATE':'false'},
                stdin=subprocess.PIPE,stdout=subprocess.PIPE,text=True)
    tasks = []
    with subprocess.Popen([native,'-m','tools.gfr29_native_replay_server'],**opts) as server:
        ready = json.loads(server.stdout.readline())
        write('protocol.json', dict(sources=hashes,native=ready,seeds=seeds,states='three archived 120k first rejection states',
              candidates='highest archived one-step score then three farthest-first actions among accepted nonterminal candidates. First index breaks ties. No rollout or Q used for selection.',
              metric='per state compare min-Q argmax vs candidate zero and empirical oracle; shared per-step noise, full remaining trajectory; no horizon cutoff. Original critics use matching soft continuation, native critics use matching ordinary continuation.'))
        for path in sources:
            job = json.loads(path.read_text()); rows = candidates(job['pool'])
            env = make_env(job['record']); audit = CollisionChecker(job['record']['true_model'])
            try:
                obs = unpack_state(env,job['state'])
                np.testing.assert_allclose(obs,job['observation'],rtol=0,atol=1e-6)
                actions = [r['action'] for r in rows]
                for r in rows:
                    c = assess(env,r['action'])
                    assert c['feasible'] and abs(c['score']-r['score'])<1e-8
                values = call(server,obs=obs.tolist(),coeff=coefficients(env,obs).tolist(),actions=actions)
                values.update({k:net.values(obs,actions).tolist() for k,net in models.items()})
                write(job['id']+'_candidates.json',dict(candidates=rows,q=values))
                for policy,net in {'native':None,**models}.items():
                    for i,a in enumerate(actions):
                        if net:
                            tasks.append((path,policy,ckpts[int(policy)],i,a))
                            continue
                        for seed in seeds:
                            filename=f"{job['id']}_{policy}_{i}_{seed}.json"
                            if (out/filename).exists():continue
                            run=rollout(env,job['state'],a,net,server,seed,audit)
                            write(filename,run)
                        print(job['id'],policy,i,flush=True)
            finally:env.close()
        server.stdin.close()
        assert server.wait()==0
    with ProcessPoolExecutor(max_workers=2, mp_context=multiprocessing.get_context('spawn')) as pool:
        for _ in pool.map(run_candidate,tasks):
            pass
    assert all(net.unchanged() for net in models.values())
    assert all(sha(Path(p))==h for p,h in hashes.items())
    write('status.json',dict(completed=True,actor_updates=0,critic_updates=0,rollouts=144,source_hashes_verified=True))

if __name__=='__main__':
    main()
