"""Read-only diagnostics of frozen Critic fits; never update any weights."""
import argparse
import json
from pathlib import Path
import numpy as np
import torch
from tools.gfr3_sac import Critic
from tools.gfr2_train_shared_bc import cuda_device
from tools.gfr1_remount_evaluate import dump, sha


def run(root, original):
    device = cuda_device()
    splits = ('fit', 'fresh_test', 'fresh_development', 'trajectory_validation', 'installation_test')
    data = {}
    for name in splits:
        with np.load(root / f'data/{name}.npz') as archive:
            data[name] = {k: archive[k].copy() for k in archive.files}
    fit = data['fit']; _, fit_indices = np.unique(fit['group'], return_index=True)
    models = {'original_60k': original, **{mode: root / mode / 'critic_final.pt'
              for mode in ('matched_td', 'terminal_anchors')}}
    result = dict(scope='read-only diagnostics, no gradients applied; immediate feasibility ordering is not a long-horizon Q ground truth',
                  inputs={str(p): sha(p) for p in models.values()}, models={})
    for mode, path in models.items():
        saved = torch.load(path, map_location=device, weights_only=True)
        nets = [Critic(np.zeros(128), np.ones(128)).to(device) for _ in range(2)]
        for net, name in zip(nets, ('q1', 'q2')):
            net.load_state_dict(saved[name]); net.eval()
        mean = nets[0].mean.cpu().numpy(); scale = nets[0].scale.cpu().numpy()
        fit_obs = (fit['observations'][fit_indices] - mean) / scale
        model_result = dict(alpha=float(saved['log_alpha'].exp()), splits={})
        for name, d in data.items():
            obs = torch.as_tensor(d['observations'], device=device)
            action = torch.as_tensor(d['actions'], device=device)
            with torch.no_grad():
                qs = np.stack([net(obs, action).ravel().cpu().numpy() for net in nets])
            q = qs.min(0); terminal = d['terminals'].ravel() == 1
            fail = d['feasible'].ravel() == 0; goal = terminal & ~fail
            gids, starts = np.unique(d['group'], return_index=True)
            unique_obs = d['observations'][starts]
            z = (unique_obs - mean) / scale
            distance = np.sqrt(np.mean((z[:, None, :] - fit_obs[None, :, :]) ** 2, axis=2))
            if name == 'fit':
                np.fill_diagonal(distance, np.inf)
            nearest = distance.min(1)
            groups = []
            for gid, nearest_distance in zip(gids, nearest):
                idx = np.flatnonzero(d['group'] == gid)
                f, s = fail[idx], goal[idx]
                mixed = f.any() and (~f).any()
                pair_accuracy = None
                if f.any() and s.any():
                    # Only true failure vs true goal pairs have exact Q targets.
                    difference = q[idx][s, None] - q[idx][f][None, :]
                    pair_accuracy = float(np.mean((difference > 0) + .5 * (difference == 0)))
                groups.append(dict(group=int(gid), count=len(idx), failures=int(f.sum()), goals=int(s.sum()),
                    mixed=bool(mixed), q_range=float(np.ptp(q[idx])),
                    terminal_pair_accuracy=pair_accuracy,
                    rejected_q_mean=float(q[idx][f].mean()) if f.any() else None,
                    rejected_q_mae=float(np.abs(q[idx][f] - d['rewards'][idx][f]).mean()) if f.any() else None,
                    goal_q_mean=float(q[idx][s].mean()) if s.any() else None,
                    nearest_fit_state_rms=float(nearest_distance)))
            row = dict(states=len(gids), failure_states=int(len(np.unique(d['group'][fail]))),
                goal_states=int(len(np.unique(d['group'][goal]))),
                mixed_states=sum(g['mixed'] for g in groups),
                mixed_exact_terminal_states=sum(g['terminal_pair_accuracy'] is not None for g in groups),
                failure_count=int(fail.sum()), failure_positive_fraction=float(np.mean(q[fail] > 0)),
                goal_count=int(goal.sum()), goal_negative_fraction=float(np.mean(q[goal] < 0)) if goal.any() else None,
                nearest_state_rms_median=float(np.median(nearest)),
                max_abs_normalized_feature=float(np.max(np.abs(z))),
                per_state=groups)
            mixed = [g for g in groups if g['mixed']]
            row['mixed_q_range_median'] = float(np.median([g['q_range'] for g in mixed])) if mixed else None
            row['mixed_q_range_below_one_fraction'] = float(np.mean([g['q_range'] < 1 for g in mixed])) if mixed else None
            row['turn_speed_range'] = [float(unique_obs[:, 2].min()), float(unique_obs[:, 2].max())]
            row['slide_speed_normalized_range'] = [float(unique_obs[:, 3].min()), float(unique_obs[:, 3].max())]
            model_result['splits'][name] = row
        result['models'][mode] = model_result
        del saved, nets
    dump(root / 'frozen_critic_diagnosis.json', result)
    for mode, item in result['models'].items():
        print(mode, 'alpha', item['alpha'])
        for split, row in item['splits'].items():
            print(split, json.dumps({k: v for k, v in row.items() if k != 'per_state'}))


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root', type=Path, required=True)
    p.add_argument('--original', type=Path, required=True)
    a = p.parse_args()
    run(a.root, a.original)
