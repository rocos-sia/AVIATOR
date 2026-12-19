"""Cache current-state geometry for the unchanged frozen-Critic dataset."""
import argparse
import json
from pathlib import Path
from types import SimpleNamespace
import numpy as np
from tools.gfr1_remount_evaluate import dump, sha
from tools.gfr4_common import KEYS, require_memory_limit
from tools.gfr11_success_strata import six_goals
from tools.gfr14_collision_features import prepare_cache


def read_npz(path, keys=None):
    with np.load(path) as d:
        return {k: d[k].copy() for k in (d.files if keys is None else keys)}


def load_raw(a):
    datasets = {name: read_npz(a.repair / f'data/{name}.npz') for name in
        ('fit', 'fresh_test', 'fresh_development', 'trajectory_validation', 'installation_test', 'historical_nine')}
    datasets['goals'] = read_npz(a.success / 'all_training_goals.npz')
    demos = [read_npz(p, KEYS) for p in sorted((a.artifacts / 'demonstrations').glob('*.npz'))]
    datasets['teacher'] = {k: np.concatenate([d[k] for d in demos]) for k in KEYS}
    datasets['replay'] = {k: v[:60000].copy() for k, v in read_npz(a.artifacts / 'bc/online_replay.npz', KEYS).items()}
    datasets['six_old_goals'], metadata = six_goals(SimpleNamespace(previous=a.repair, artifacts=a.artifacts))
    return datasets, metadata


def dependencies(a):
    paths = list((a.repair / 'data').glob('*'))
    paths += list((a.artifacts / 'demonstrations').glob('*.npz'))
    paths += [a.artifacts / 'bc/online_replay.npz', a.artifacts / 'bc/sac_060000.pt',
              a.success / 'all_training_goals.npz', a.success / 'goal_provenance.json',
              a.success / 'all_training_goal_strata/critic_final.pt',
              a.success / 'all_training_goal_strata/result.json', a.repair / 'terminal_sampling_diagnosis.json',
              a.source / 'shared_bc/actor_round_2.pt']
    records = []
    for split in ('train', 'development'):
        manifest = a.source / f'dataset/{split}.json'; paths.append(manifest)
        records.extend(json.loads(manifest.read_text())['records'])
    paths.extend(Path(p) for p in {r.get('estimated_model', r['model']) for r in records})
    return paths


def main(a):
    require_memory_limit()
    a.output.mkdir(parents=True, exist_ok=False)
    paths = dependencies(a)
    paths += [Path(__file__), Path(__file__).with_name('gfr14_collision_features.py'),
              Path(__file__).with_name('audit_static_collision.py'), Path(__file__).with_name('validate_online_lift.py')]
    frozen = {str(p.resolve()): sha(p) for p in paths}
    dump(a.output / 'data_protocol.json', dict(current_state_geometry_only=True,
        training_data_unchanged=True, validation_labels_not_used=True,
        model_source='estimated installation selected from existing observation geometry',
        feature='four nearest distinct body/wall pairs per arm: margin, horizontal drift, two null-action derivatives, part index',
        finite_difference='Check each chunk first state, fixed selected body point, three physical motion directions',
        training_inference_device='CUDA; geometry preprocessing is MuJoCo CPU', frozen=frozen))
    try:
        data, _ = load_raw(a)
        prepare_cache(data, a.source, a.output, a.workers)
        assert all(sha(p) == h for p, h in frozen.items())
        dump(a.output / 'status.json', dict(phase='geometry_ready', execution_completed=True,
            actor_updates=0, geometry_checks_passed=True, training_started=False))
    except BaseException as error:
        dump(a.output / 'status.json', dict(phase='geometry_stopped_error', error=repr(error),
            execution_completed=False, actor_updates=0))
        raise


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    for name in ('artifacts', 'source', 'repair', 'success', 'output'):
        p.add_argument('--'+name, type=Path, required=True)
    p.add_argument('--workers', type=int, default=3)
    a = p.parse_args()
    for name in ('artifacts', 'source', 'repair', 'success', 'output'):
        setattr(a, name, getattr(a, name).resolve())
    main(a)
