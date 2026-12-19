"""Read-only failure-type, same-state and geometric-proxy diagnostics."""
import argparse
import json
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import torch
from tools.gfr1_remount_evaluate import dump, sha
from tools.gfr2_train_shared_bc import cuda_device
from tools.gfr3_sac import Critic, GaussianActor
from tools.gfr14_collision_features import GeometricCritic


def load_models(root):
    device = cuda_device(); models = {}
    for mode in ('zero_geometry', 'local_geometry'):
        ck = torch.load(root / mode / 'critic_final.pt', map_location=device, weights_only=True)
        actor = GaussianActor(np.zeros(128), np.ones(128)).to(device)
        actor.load_state_dict(ck['actor']); actor.requires_grad_(False)
        nets = {}
        for key in ('q1', 'q2', 'target1', 'target2'):
            net = GeometricCritic(Critic(np.zeros(128), np.ones(128)).to(device), mode == 'local_geometry')
            net.load_state_dict(ck[key]); net.requires_grad_(False); net.eval(); nets[key] = net
        models[mode] = SimpleNamespace(actor=actor, device=device, alpha=float(ck['log_alpha'].exp()), **nets)
    return models


def summarize(q, rewards, mask):
    if not mask.any():
        return dict(count=0)
    q, rewards = q[mask], rewards[mask]
    error = q-rewards
    return dict(count=len(q), q_mean=float(q.mean()), mae=float(np.abs(error).mean()),
        optimistic_over_two_fraction=float((error>2).mean()), positive_fraction=float((q>0).mean()))


def run(a):
    models = load_models(a.root)
    with np.load(a.root / 'geometry_cache.npz') as d:
        lookup = {o.tobytes(): i for i, o in enumerate(d['observations'])}; coefficients = d['coefficients'].copy()
    with np.load(a.coverage / 'data/transitions.npz') as archive:
        coverage = {k: archive[k].copy() for k in archive.files}
    result = dict(scope='Read-only. First-pass acceptance and within-state Q choice are operational probes, not exact long-horizon Q targets.',
        inputs={str(a.root / m / 'critic_final.pt'): sha(a.root / m / 'critic_final.pt') for m in models}, splits={})
    for split in ('fit', 'fresh_test', 'fresh_development', 'trajectory_validation', 'installation_test', 'historical_nine'):
        with np.load(a.repair / f'data/{split}.npz') as d:
            data = {k: d[k].copy() for k in d.files}
        c = coefficients[[lookup[o.tobytes()] for o in data['observations']]].reshape(-1, 8, 5)
        action = data['actions']
        predicted = c[..., 0]+c[..., 1]+c[..., 2]*action[:, None, 0]+c[..., 3]*action[:, None, 1]
        margin = np.minimum(c[..., 0].min(1), predicted.min(1))
        fail = data['feasible'] == 0; masks = dict(all_failures=fail)
        geometry_stats = dict(linear_proxy_reject_fraction=float((margin<0).mean()),
            rejected_label_proxy_accept_fraction=float((margin[fail]>=0).mean()),
            feasible_label_proxy_reject_fraction=float((margin[~fail]<0).mean()))
        if split in ('fresh_test', 'trajectory_validation', 'installation_test'):
            idx = np.flatnonzero(np.isin(coverage['group'], np.unique(data['group'])))
            np.testing.assert_array_equal(coverage['observations'][idx], data['observations'])
            np.testing.assert_array_equal(coverage['actions'][idx], action)
            clearance = coverage['failure_clearance'][idx].astype(bool)
            joint = coverage['failure_joint'][idx].astype(bool)
            speed = coverage['failure_speed'][idx].astype(bool)
            masks.update(clearance_only=fail & clearance & ~joint & ~speed,
                joint_only=fail & joint & ~clearance & ~speed,
                both_clearance_joint=fail & clearance & joint,
                clearance_proxy_detected=fail & clearance & (margin<0),
                clearance_proxy_missed=fail & clearance & (margin>=0))
            geometry_stats.update(clearance_failures=int(clearance.sum()),
                clearance_proxy_missed=int((clearance & (margin>=0)).sum()),
                clearance_proxy_recall=float((margin[clearance]<0).mean()),
                worst_missed_margin_mm=float(margin[clearance & (margin>=0)].max()) if (clearance & (margin>=0)).any() else None)
        per_model = {}
        x = torch.tensor(np.concatenate((data['observations'], c.reshape(-1, 40)), 1), device=models['local_geometry'].device)
        act = torch.tensor(action, device=x.device)
        for mode, model in models.items():
            with torch.no_grad():
                q1 = model.q1(x, act).ravel().cpu().numpy(); q2 = model.q2(x, act).ravel().cpu().numpy()
            q = np.minimum(q1, q2)
            mixed = []
            exact_pairs = []
            for gid in np.unique(data['group']):
                ids = np.flatnonzero(data['group'] == gid)
                f = fail[ids]; success = (data['terminals'][ids] == 1) & ~f
                if f.any() and (~f).any():
                    picked = ids[int(np.argmax(q[ids]))]
                    mixed.append(dict(group=int(gid), selected_index=int(picked),
                        selected_failed=bool(fail[picked]), selected_q=float(q[picked]),
                        best_passing_q=float(q[ids][~f].max()),
                        best_failing_q=float(q[ids][f].max())))
                if f.any() and success.any():
                    diff = q[ids][success, None]-q[ids][f][None, :]
                    exact_pairs.append(dict(group=int(gid), accuracy=float(np.mean((diff>0)+.5*(diff==0)))))
            error1, error2 = q1[fail]-data['rewards'][fail], q2[fail]-data['rewards'][fail]
            per_model[mode] = dict(by_failure_type={name: summarize(q, data['rewards'], mask) for name, mask in masks.items()},
                mixed_states=len(mixed), top_q_rejected_states=sum(row['selected_failed'] for row in mixed),
                exact_terminal_pairs=exact_pairs, mixed_state_choices=mixed,
                failure_error_correlation=float(np.corrcoef(error1, error2)[0, 1]) if len(error1)>1 else None,
                both_critics_positive_failure_fraction=float(np.mean((q1[fail]>0)&(q2[fail]>0))))
        result['splits'][split] = dict(geometric_proxy=geometry_stats, models=per_model)
    dump(a.root / 'failure_structure_diagnosis.json', result)
    for split in ('fresh_test', 'fresh_development', 'fit'):
        print(split, json.dumps(result['splits'][split]['geometric_proxy']))
        for mode, model in result['splits'][split]['models'].items():
            print(mode, json.dumps({k: v for k, v in model.items() if k != 'mixed_state_choices'}))


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    for name in ('root', 'repair', 'coverage'):
        p.add_argument('--'+name, type=Path, required=True)
    run(p.parse_args())
