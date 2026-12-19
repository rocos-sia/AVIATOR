"""Matched supervised objectives for one-step joint-limit prediction."""
import argparse
import gc
import json
from pathlib import Path

import numpy as np
import torch
from torch.nn import functional as F

from tools.audit_static_collision import CollisionChecker
from tools.gfr1_remount_evaluate import dump, sha
from tools.gfr1_train_direct_only import install_guards
from tools.gfr2_teacher import make_env
from tools.gfr2_train_shared_bc import cuda_device
from tools.gfr3_demo_transitions import unpack_state
from tools.gfr3_train_sac_demo import fingerprint
from tools.gfr4_common import require_memory_limit
from tools.gfr11_critic_repair import single_step
from tools.gfr14_critic_ablation import augment_datasets
from tools.gfr14_prepare_critic_data import read_npz
from tools.gfr15_failure_supervision import metrics, new_probe
from tools.gfr17_joint_margin_data import JOINT_LIMIT, SPLITS, records

SEEDS = (11, 23, 47)
MODES = ('binary', 'margin')
UPDATES = 10000
SCALE = .001
CLIP = 5.
STEPS = (.05,.10)


def linear_margins(coefficients, action):
    return coefficients[:,:,0]+np.einsum('nij,nj->ni',coefficients[:,:,1:],action)


def plan_batches(data, seed):
    rng = np.random.default_rng(seed)
    margin = data['joint_margin']
    group = data['group']
    categories = (np.arange(len(group)), np.flatnonzero((margin>=JOINT_LIMIT)&(margin<=.005)),
                  np.flatnonzero(margin<JOINT_LIMIT))
    counts = (128,64,64)
    batches = []
    for ids,count in zip(categories,counts):
        gs, membership, n = np.unique(group[ids],return_inverse=True,return_counts=True)
        assert len(gs)
        p = 1./n[membership]
        batches.append(rng.choice(ids,size=(UPDATES,count),replace=True,p=p/p.sum()))
    return np.concatenate(batches,axis=1)


def metric_row(score, true, eligible, predicted_margin=None):
    fail = true<JOINT_LIMIT
    overall = metrics(score,fail)
    near = np.abs(true)<=.005
    row = dict(all_joints=overall, near_boundary=metrics(score[near],fail[near]) if near.any() else None,
        isolated_joint=metrics(score[eligible],fail[eligible]) if eligible.any() else None)
    if predicted_margin is not None and near.any():
        err = predicted_margin-true
        row['near_margin_mae_mrad'] = float(1000*np.abs(err[near]).mean())
        row['near_margin_p95_absolute_error_mrad'] = float(1000*np.quantile(np.abs(err[near]),.95))
    return row


def fit(net, mode, batch_plan, fit_data, seed, output):
    opt = torch.optim.Adam(net.parameters(),lr=3e-4)
    x, a, true = fit_data
    binary = (true<0.).to(torch.float32)
    with (output/'learning.jsonl').open('a',buffering=1) as log:
        for i, index in enumerate(batch_plan,1):
            prediction = net(x[index], a[index])
            if mode=='binary':
                loss = F.binary_cross_entropy_with_logits(prediction,binary[index])
            else:
                loss = F.smooth_l1_loss(prediction,true[index].clamp(-CLIP,CLIP),beta=.2)
            opt.zero_grad(set_to_none=True)
            loss.backward()
            torch.nn.utils.clip_grad_norm_(net.parameters(),10.,error_if_nonfinite=True)
            opt.step()
            if i%2000==0:
                row = dict(phase='gpu_supervision',seed=seed,mode=mode,update=i,loss=float(loss.detach()))
                log.write(json.dumps(row)+'\n')
                print(json.dumps(row),flush=True)
                dump(output/'status.json',row)


def evaluate_model(net, mode, arrays, raw):
    result = {}
    predictions = {}
    for name,(x,a,_) in arrays.items():
        with torch.no_grad():
            pred = net(x,a).cpu().numpy().ravel()
        predictions[name] = pred
        estimate = None if mode=='binary' else pred*SCALE+JOINT_LIMIT
        score = (pred>=0. if mode=='binary' else pred<0.).astype(float)
        label = raw[name]
        eligible = ~(label['clearance_violation']|label['speed_violation'])
        result[name] = metric_row(score,label['joint_margin'],eligible, estimate)
    return result,predictions


def action_gradients(net, mode, arrays):
    x,a,_ = arrays['probe']
    a = a.detach().clone().requires_grad_(True)
    scale = -1. if mode=='binary' else 1.
    return torch.autograd.grad(scale*net(x,a).sum(),a)[0].detach().cpu().numpy()


def probe_actions(a, raw, gradients):
    install_guards()
    input_ = raw['probe']
    coefficients = input_['linear']
    nominal = input_['actions']
    chosen = linear_margins(coefficients,nominal).argmin(axis=1)
    analytic = coefficients[np.arange(len(chosen)),chosen,1:]
    gradients = dict(gradients, linear=analytic)
    metadata = json.loads((a.data/'probe_metadata.json').read_text())
    repository = records(a)
    rows = []
    for case in sorted({p['case'] for p in metadata}):
        record = repository[case]
        env = make_env(record)
        audit = CollisionChecker(record['true_model'])
        try:
            for probe in (p for p in metadata if p['case']==case):
                idx = probe['index']; state = input_['states'][idx]
                old = nominal[idx]
                original = float(input_['joint_margin'][idx])
                for mode,direction in gradients.items():
                    vector = direction[idx]
                    norm = np.linalg.norm(vector)
                    unit = vector/norm if norm>1e-12 else np.zeros(2)
                    for step in STEPS:
                        proposed = np.clip(old+step*unit,-1,1).astype(np.float32)
                        unpack_state(env,state)
                        _,_,_,_,passed = single_step(env,audit,proposed)
                        candidate = env._last_direct_candidate
                        m = candidate['joint_limit_margin_rad']
                        rows.append(dict(**probe,mode=mode,step=step,
                            moved=float(np.linalg.norm(proposed-old)), gradient_norm=float(norm),
                            original_action=old.tolist(),proposed_action=proposed.tolist(),
                            original_margin_rad=original,actual_margin_rad=m,delta_margin_rad=m-original,
                            original_accepted=bool(input_['accepted'][idx]),accepted=passed,
                            original_joint_failed=original<JOINT_LIMIT,joint_failed=m<JOINT_LIMIT))
        finally:
            env.close()
            del env,audit
            gc.collect()
    return rows


def summarize_probes(rows):
    out = {}
    for mode in sorted({r['mode'] for r in rows}):
        out[mode] = {}
        for step in STEPS:
            q = [r for r in rows if r['mode']==mode and r['step']==step]
            rejected = [r for r in q if not r['original_accepted']]
            accepted = [r for r in q if r['original_accepted']]
            joint = [r for r in rejected if r['original_joint_failed']]
            out[mode][str(step)] = dict(states=len(q),margin_improved=sum(r['delta_margin_rad']>1e-8 for r in q),
                margin_decreased=sum(r['delta_margin_rad']< -1e-8 for r in q),
                original_rejected=len(rejected),rescued=sum(r['accepted'] for r in rejected),
                original_accepted=len(accepted),new_rejections=sum(not r['accepted'] for r in accepted),
                original_joint_rejected=len(joint),joint_limit_cleared=sum(not r['joint_failed'] for r in joint),
                mean_delta_margin_mrad=1000*float(np.mean([r['delta_margin_rad'] for r in q])))
    return out


def main(a):
    require_memory_limit()
    a.output.mkdir(parents=True,exist_ok=False)
    device = cuda_device()
    ready = json.loads((a.data/'status.json').read_text())
    assert ready['phase']=='ready'
    raw = {name:read_npz(a.data/f'{name}.npz') for name in (*SPLITS,'probe')}
    frozen = {str(p):sha(p) for p in [*a.data.glob('*.npz'),a.data/'probe_metadata.json',
                    a.geometry/'geometry_cache.npz',a.geometry/'local_geometry/critic_final.pt',Path(__file__)]}
    fit_states = {o.tobytes() for o in raw['fit']['observations']}
    for name in ('fresh_test','fresh_development','probe'):
        assert not any(o.tobytes() in fit_states for o in raw[name]['observations'])
    data = augment_datasets(raw,a.geometry/'geometry_cache.npz')
    arrays = {k:(torch.as_tensor(d['observations'],device=device),torch.as_tensor(d['actions'],device=device),
                 torch.as_tensor((d['joint_margin']-JOINT_LIMIT)/SCALE,device=device,dtype=torch.float32)[:,None])
              for k,d in data.items()}
    ck = torch.load(a.geometry/'local_geometry/critic_final.pt',map_location=device,weights_only=True)
    dump(a.output/'protocol.json',dict(gpu=torch.cuda.get_device_name(),seeds=SEEDS,updates_per_seed=UPDATES,
        inputs=frozen,split_counts=ready['counts'],optimizer='Adam 3e-4, gradient norm10',
        same_initialization_and_batches=True, batch='State-balanced 128 all,64 feasible within 5 mrad,64 joint violations',
        scope='One joint-limit condition only. Held-out labels are current closed-chain acceptance audit in simulation.',
        regression='Signed joint slack against the existing tolerance, 1 mrad/unit, clip ±5 units, Huber beta .2',
        binary='Reject logit BCE, threshold .5',
        linear='Untrained control from current-state lift; evaluates joint margins only',
        perturbations=STEPS,actor_updates=0,td_updates=0))
    results = {'linear':{}, 'seeds':{}}
    for name,d in raw.items():
        est = linear_margins(d['linear'],d['actions']).min(axis=1)
        eligible = ~(d['clearance_violation']|d['speed_violation'])
        results['linear'][name] = metric_row((est<JOINT_LIMIT).astype(float),d['joint_margin'],eligible,est)
    gradients = {}
    for seed in SEEDS:
        plan = plan_batches(raw['fit'],seed)
        np.savez_compressed(a.output/f'batches_{seed}.npz',indices=plan)
        tensors = torch.as_tensor(plan,device=device)
        identity = None
        results['seeds'][str(seed)] = {}
        for mode in MODES:
            net = new_probe(ck,device,seed)
            current = fingerprint(net)
            if identity is None:
                identity = current
            assert current==identity
            fit(net,mode,tensors,arrays['fit'],seed,a.output)
            net.eval()
            score,predictions = evaluate_model(net,mode,arrays,raw)
            torch.save(dict(state_dict=net.state_dict(),domain='joint_limit_only',mode=mode,seed=seed),
                       a.output/f'{mode}_{seed}.pt')
            np.savez_compressed(a.output/f'{mode}_{seed}_predictions.npz',**predictions)
            gradients[f'{mode}_{seed}'] = action_gradients(net,mode,arrays)
            results['seeds'][str(seed)][mode] = score
        dump(a.output/'results.json',results)
    dump(a.output/'status.json',dict(phase='auditing_perturbations',actor_updates=0,td_updates=0))
    probes = probe_actions(a,raw,gradients)
    dump(a.output/'perturbations.json',probes)
    results['perturbations'] = summarize_probes(probes)
    assert all(sha(p)==h for p,h in frozen.items())
    dump(a.output/'results.json',results)
    dump(a.output/'status.json',dict(phase='completed_joint_only_diagnostic',execution_completed=True,
        long_horizon_critic_qualified=False,actor_updates=0,td_updates=0,
        probe_states=len(raw['probe']['actions']),audited_trials=len(probes)))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for name in ('source','coverage','geometry','data','output'):
        p.add_argument('--'+name,type=Path,required=True)
    args=p.parse_args()
    try:
        main(args)
    except BaseException as error:
        if args.output.exists():
            dump(args.output/'status.json',dict(phase='error',error=repr(error),actor_updates=0,td_updates=0))
        raise
