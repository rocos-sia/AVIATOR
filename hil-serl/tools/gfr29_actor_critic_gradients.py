"""Frozen gradient attribution on pre-refusal, common feasible states."""
import json
from pathlib import Path

import numpy as np
import torch
from torch.nn import functional as F

from tools.gfr1_remount_evaluate import dump, sha
from tools.gfr1_train_direct_only import install_guards
from tools.gfr2_teacher import make_env
from tools.gfr3_demo_transitions import unpack_state
from tools.gfr3_sac import GaussianActor
from tools.gfr4_common import require_memory_limit
from tools.gfr14_collision_features import LocalGeometry
from tools.gfr19_continuation_fit import JointCritic
from tools.gfr20_structured_advantage import ScheduledCritic
from tools.gfr27_seed_pair import feature
from tools.gfr27_teacher_preflight import query_teacher
from tools.gfr28_checkpoint_regression import ROOT, OUT as REPLAY, inputs, read, trial

OUT = Path('outputs/gfr29_frozen_gradients_20261201')
DEVICE = torch.device('cuda:0')
BATCHES = 64
RADIUS = .05


def tensor(x):
    return torch.as_tensor(x, device=DEVICE, dtype=torch.float32)


def unit(v):
    return v / max(np.linalg.norm(v), 1e-12)


def cosine(a, b):
    if min(np.linalg.norm(a), np.linalg.norm(b)) < 1e-10:
        return None
    return float(np.dot(unit(a), unit(b)))


def flat_grad(value, params, retain=False):
    grads = torch.autograd.grad(value, params, retain_graph=retain, allow_unused=True)
    return torch.cat([(torch.zeros_like(p) if g is None else g).reshape(-1) for p, g in zip(params, grads)])


def networks(seed):
    folder = ROOT / f'seed_{seed}'
    path = folder/'SAC_40000.pt'
    assert sha(path) == read(REPLAY/'manifest.json')['checkpoints'][str(path)]
    ck = torch.load(path, map_location=DEVICE, weights_only=True)
    actor = GaussianActor(np.zeros(128), np.ones(128)).to(DEVICE).eval()
    actor.load_state_dict(ck['actor'])
    critics = torch.nn.ModuleList([ScheduledCritic(JointCritic(DEVICE)).to(DEVICE) for _ in range(2)])
    critics.load_state_dict(ck['critics'])
    return actor, critics.eval().requires_grad_(False), ck['log_alpha'].exp().detach()


def qvalue(critics, x, a):
    return torch.minimum(critics[0](x,a), critics[1](x,a))


def batch_directions(seed, actor, critics, alpha):
    """Independent draws with the checkpoint's 40k replay pools and the original sampler."""
    def pool(path):
        with np.load(path) as z:
            return tensor(z['obs']), tensor(z['act'])
    folder = ROOT / f'seed_{seed}'
    static = pool(ROOT/'demonstrations.npz')
    with np.load(ROOT/'demonstrations.npz') as z:
        ids = [np.flatnonzero(z['source'] == i) for i in range(3)]
    live = pool(folder/'teacher_40000.npz')
    student, _ = pool(folder/'student_40000.npz')
    rng = np.random.default_rng(314159 + seed)
    torch.manual_seed(271828+seed)
    params = tuple(actor.parameters())
    batches = []
    norms, clip_factors = [], []
    for _ in range(BATCHES):
        sel = np.concatenate([rng.choice(group, n) for group,n in zip(ids,(80,16,16))])
        lid = rng.integers(len(live[0]), size=16)
        dx, da = [torch.cat([s[sel], l[lid]]) for s,l in zip(static,live)]
        x = torch.cat([dx, student[rng.integers(len(student), size=128)]])
        sampled, logp = actor.sample(x[:,:128])
        gq = flat_grad(qvalue(critics, x, sampled).mean(), params, True)
        gh = flat_grad(-alpha*logp.mean(), params)
        gbc = flat_grad(-F.mse_loss(actor(dx[:,:128]), da), params)
        mat = torch.stack((gq, gbc, gh))
        norms.append([float(v.norm()) for v in mat])
        # The original code clips the summed Actor gradient at norm 1 before Adam.
        factor = (1.0/(mat.sum(dim=0).norm()+1e-6)).clamp(max=1.)
        clip_factors.append(factor.item())
        batches.append(mat*factor)
    return torch.stack(batches), norms, clip_factors


def local_q(critics, x, action):
    a = tensor(action).reshape(1, 2).requires_grad_(True)
    q = qvalue(critics, tensor(x)[None], a)
    return torch.autograd.grad(q.sum(), a)[0][0].detach().cpu().numpy(), q.item()


def physics(env, state, geo, action, name):
    unpack_state(env, state)
    _, _, _, ok, q, d = trial(env, geo, action)
    if name == 'clearance':
        return ok, (d-env.d_safe)*1000
    joint, side = name.split()
    idx = (7 if joint[0]=='R' else 0) + int(joint[1:])-1
    return ok, 1000*(env.lookup.joint_upper.ravel()[idx]-q[idx] if side=='upper'
                     else q[idx]-env.lookup.joint_lower.ravel()[idx])


def projected_grads(actor, obs, batches):
    act = actor(tensor(obs))
    params = tuple(actor.parameters())
    jac = torch.stack([flat_grad(act[i], params, i==0) for i in range(2)])
    return (batches @ jac.T).detach().cpu().numpy().astype(float)


def moved(a, direction, radius=RADIUS):
    return np.clip(a + radius*unit(direction), -1, 1).astype(np.float32)


def continuation(env, geo, actor, critics, state, at, fail, length, sign):
    obs = unpack_state(env, state)
    for step in range(at, min(fail+16,length)+1):
        with torch.no_grad():
            a = actor(tensor(obs)).cpu().numpy()
        if sign and step < fail:
            g, _ = local_q(critics, feature(obs, geo, length), a)
            a = moved(a, sign*g)
        obs, done, stop, _, _, _ = trial(env, geo, a)
        if done:
            return dict(stop=stop, step=step)
    return dict(stop='cap', step=step)


def diagnose(job, actor, critics, batches):
    seed, _, rec, _, late = job
    stem = f"s{seed}__{rec['case'].replace('/', '__')}"
    reference = read(REPLAY/(stem+'.json'))
    name, fail = reference['constraint'], late['steps']
    rows, branches = [], []
    env = make_env(rec)
    geo = LocalGeometry(rec['true_model'])
    length = 2*(len(env._traj['x'])-1)
    try:
        with np.load(REPLAY/(stem+'.npz')) as saved:
            states, xx, pairs, passes, margins, qs = [saved[k] for k in
                    ('states','features','actions','passed','margin','q_heads')]
        for lead in (16,8,7,6,5,4,3,2,1):
            idx = fail-lead-1
            assert idx>=0 and passes[idx].all()
            state, x = states[idx], xx[idx]
            early, a = pairs[idx]
            obs = unpack_state(env,state)
            np.testing.assert_allclose(obs,x[:128],atol=1e-6,rtol=0)
            np.testing.assert_allclose(actor(tensor(obs)).detach().cpu().numpy(), a, atol=1e-6,rtol=0)
            qg,q = local_q(critics,x,a)
            np.testing.assert_allclose(q,qs[idx,1,1].min(),atol=2e-4,rtol=1e-5)
            teacher, _ = query_teacher(env,geo,state,obs,idx+1)
            pred = projected_grads(actor,obs,batches)
            mean = pred.mean(axis=0)
            mt = (teacher[0]-a) if teacher is not None else None
            directions = dict(Q=qg, train_Q=mean[0], train_BC=mean[1], entropy=mean[2], train_SAC=mean[0]+mean[2], train_sum=mean.sum(axis=0))
            if mt is not None:
                directions['same_teacher_BC'] = mt
            base_ok, base = physics(env,state,geo,a,name)
            assert base_ok and abs(base-margins[idx,1])<1e-7
            physical_grad=[]
            for e in np.eye(2, dtype=np.float32):
                ap, am = np.clip(a+.002*e,-1,1), np.clip(a-.002*e,-1,1)
                physical_grad.append((physics(env,state,geo,ap,name)[1]-physics(env,state,geo,am,name)[1])/np.dot(ap-am,e))
            physical_grad=np.array(physical_grad)
            tests={}
            for key,v in directions.items():
                ok,margin=physics(env,state,geo,moved(a,v),name)
                tests[key]=dict(vector=v.tolist(),norm=float(np.linalg.norm(v)),cos_margin=cosine(v,physical_grad),
                                accepted=ok,delta_margin=float(margin-base))
            row=dict(step=idx+1,lead=lead,old=early.tolist(),late=a.tolist(),q=q,
                     q_old=float(qs[idx,1,0].min()),base_margin=base,old_margin=float(margins[idx,0]),
                     teacher=None if teacher is None else teacher[0].tolist(),directions=tests,
                     physical_gradient=physical_grad.tolist(),cos_Q_old=cosine(qg,early-a),
                     cos_Q_teacher=None if mt is None else cosine(qg,mt),
                     cos_batch_Q_BC=cosine(mean[0],mean[1]),
                     batches_improve_linear=(pred@physical_grad>0).mean(axis=0).tolist(),
                     sum_batches_improve_linear=float((pred.sum(axis=1)@physical_grad>0).mean()))
            rows.append(row)
            if lead in (4,8):
                branch={key:continuation(env,geo,actor,critics,state,idx+1,fail,length,sign)
                        for key,sign in [('base',0),('plus',1),('minus',-1)]}
                assert branch['base']==dict(stop='direct_rejected',step=fail)
                branches.append(dict(at=idx+1,**branch))
        dump(OUT/(stem+'.json'),dict(seed=seed,case=rec['case'],constraint=name,fail=fail,rows=rows,branches=branches))
        print(stem,flush=True)
    finally:
        env.close()


def main():
    require_memory_limit()
    install_guards()
    torch.set_num_threads(1)
    OUT.mkdir(exist_ok=True, parents=True)
    for seed in (11,23):
        actor,critics,alpha = networks(seed)
        actor_hash = [p.detach().clone() for p in actor.parameters()]
        batches,norms,factors = batch_directions(seed,actor,critics,alpha)
        means=batches.mean(dim=0)
        dump(OUT/f'batches_{seed}.json',dict(seed=seed,alpha=float(alpha),batches=BATCHES,
             unclipped_parameter_norms=norms,clip_factors=factors,mean_parameter_norm=[float(v.norm()) for v in means],
             parameter_cos_Q_BC=float(F.cosine_similarity(means[0],means[1],dim=0)),order=['Q','BC','entropy']))
        for job in inputs():
            if job[0]==seed:
                diagnose(job,actor,critics,batches)
        assert all(torch.equal(p,ref) for p,ref in zip(actor.parameters(),actor_hash))
        del batches,means
    dump(OUT/'complete.json',dict(rows=81,cases=9,device=torch.cuda.get_device_name(),radius=RADIUS,
         actor_updates=0,critic_updates=0,source_sha256=sha(__file__)))


if __name__=='__main__':
    main()
