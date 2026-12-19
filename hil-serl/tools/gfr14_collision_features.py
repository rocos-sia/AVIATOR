"""Current-state, action-differentiable local wall geometry for a training Critic.

Uses the SAME point clouds and signed box distance as CollisionChecker. No
endpoint, swept acceptance, QP, governor, reward or next-state label is queried.
This first ablation covers wall clearance, not every possible contact pair.
"""
import gc
import json
import multiprocessing as mp
from pathlib import Path
import time
import mujoco
import numpy as np
import torch
from torch import nn
from torch.nn import functional as F

from tools.audit_static_collision import CollisionChecker
from tools.validate_differential_lift import AviatorClosure
from tools.validate_online_lift import analytic_constraint_matrices
from tools.gfr1_remount_evaluate import ROOT, dump
from tools.gfr2_shared_env import relative_geometry, geometry_features

DT, RMAX, SAFE, SCALE = .005, 1.5, .005, .001
PAIRS_PER_ARM = 4
COEFFICIENTS = 2 * PAIRS_PER_ARM * 5


def box_distance_gradient(local, half, sign):
    excess = np.abs(local) - half
    positive = np.maximum(excess, 0.)
    outside = np.linalg.norm(positive, axis=-1)
    distance = np.where(outside > 0, outside, sign * local[..., 2] - half[2])
    grad = np.zeros_like(local)
    mask = outside > 0
    grad[mask] = np.sign(local[mask]) * positive[mask] / outside[mask, None]
    grad[~mask, 2] = sign
    return distance, grad


class LocalGeometry(CollisionChecker):
    error = AviatorClosure.error

    def __init__(self, path):
        super().__init__(str(path))
        assert self.wheel_adr == [0, 1] and self.joint_adr == list(range(2, 16))
        self.handle = [mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, s)
                       for s in ('left_handle', 'right_handle')]
        self.tcp = [mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, s)
                    for s in ('left_tcp', 'right_tcp')]
        self.body_code = {}
        for arm in (0, 1):
            bodies = sorted({body for owner, body, _ in self.clouds if owner == arm})
            for i, body in enumerate(bodies):
                self.body_code[body] = i / max(1, len(bodies)-1)

    def extract(self, obs, verify=False):
        obs = np.asarray(obs)
        x = obs[:2].astype(float) * [1., .1]
        xdot = obs[2:4].astype(float) * [1., .1]
        q = obs[4:18].astype(float) * np.pi
        basis = obs[64:92].astype(float).reshape(14, 2)
        error, aq, ax = analytic_constraint_matrices(self, x, q)
        h = np.linalg.pinv(aq, rcond=1e-10) @ (-2. * error - ax @ xdot)
        # dq/dr uses the exact transported axes already visible to the Actor.
        if np.max(np.abs(aq @ basis)) > 2e-5:
            raise AssertionError('Observation null axes do not match estimated installation')
        candidates = {}
        for owner, body, points in self.clouds:
            world = points @ self.data.xmat[body].reshape(3, 3).T + self.data.xpos[body]
            for wi, ((center, half, rotation), sign) in enumerate(zip(self.walls, self.wall_sign)):
                local = (world-center) @ rotation
                distances, gradients = box_distance_gradient(local, half, sign)
                i = int(np.argmin(distances))
                key = (body, wi)
                if key not in candidates or distances[i] < candidates[key]['distance']:
                    candidates[key] = dict(owner=owner, body=body, wall=wi, distance=float(distances[i]),
                        point=points[i].astype(float), world=world[i].copy(), gradient=rotation @ gradients[i])
        minimum = min(c['distance'] for c in candidates.values())
        observation_error = abs(minimum - float(obs[30]) * .01)
        if observation_error > 2e-6:
            raise AssertionError(('Current-state clearance reconstruction error', observation_error))
        selected = []
        for arm in (0, 1):
            choices = sorted((c for c in candidates.values() if c['owner'] == arm),
                             key=lambda c: (c['distance'], c['body'], c['wall']))
            if len(choices) < PAIRS_PER_ARM:
                raise AssertionError('Not enough distinct body/wall pairs')
            selected.extend(choices[:PAIRS_PER_ARM])
        coefficients = []
        for c in selected:
            jac = np.zeros((3, self.model.nv))
            mujoco.mj_jac(self.model, self.data, jac, None, c['world'], c['body'])
            g = c['gradient'] @ jac
            drift = g[:2] @ xdot + g[2:16] @ h
            controls = g[2:16] @ basis * RMAX
            coefficients.append([(c['distance']-SAFE)/SCALE, DT*drift/SCALE,
                                 DT*controls[0]/SCALE, DT*controls[1]/SCALE, self.body_code[c['body']]])
        coefficients = np.asarray(coefficients, np.float32)
        derivative_error = 0.
        if verify:
            # Keep the selected body point fixed; do not differentiate through
            # a closest-point switch. Check the physical local derivative.
            for j, (xv, qv) in enumerate([(xdot, h), (np.zeros(2), basis[:, 0]*RMAX),
                                         (np.zeros(2), basis[:, 1]*RMAX)]):
                measured = []
                for sign in (-1., 1.):
                    self.data.qpos[:] = 0.
                    self.data.qpos[:2] = x + sign*1e-6*xv
                    self.data.qpos[2:16] = q + sign*1e-6*qv
                    mujoco.mj_forward(self.model, self.data)
                    distances = []
                    for c in selected:
                        center, half, rotation = self.walls[c['wall']]
                        point = self.data.xmat[c['body']].reshape(3, 3) @ c['point'] + self.data.xpos[c['body']]
                        local = ((point-center) @ rotation)[None]
                        d, _ = box_distance_gradient(local, half, self.wall_sign[c['wall']])
                        distances.append(d[0])
                    measured.append(np.array(distances))
                finite = (measured[1]-measured[0])/(2e-6)*DT/SCALE
                derivative_error = max(derivative_error, float(np.max(np.abs(finite-coefficients[:, j+1]))))
            if derivative_error > 1e-3:
                raise AssertionError(('Finite-difference geometry derivative mismatch', derivative_error))
        if not np.isfinite(coefficients).all():
            raise FloatingPointError('Nonfinite local geometry')
        return coefficients.ravel(), dict(clearance_error_m=observation_error,
            derivative_error_scaled=derivative_error,
            names=[dict(body=mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_BODY, c['body']),
                        wall=c['wall'], distance_m=c['distance']) for c in selected])


def feature_job(job):
    path, indices, observations = job
    geometry = LocalGeometry(path)
    features = []
    max_clearance = max_derivative = 0.
    started = time.perf_counter()
    for i, obs in enumerate(observations):
        feature, audit = geometry.extract(obs, verify=i == 0)
        features.append(feature)
        max_clearance = max(max_clearance, audit['clearance_error_m'])
        max_derivative = max(max_derivative, audit['derivative_error_scaled'])
    result = (indices, np.asarray(features, np.float32), dict(model=path, count=len(indices),
        seconds=time.perf_counter()-started, max_clearance_error_m=max_clearance,
        max_derivative_error_scaled=max_derivative))
    del geometry
    gc.collect()
    return result


def geometry_registry(source):
    records = sum([json.loads((source / f'dataset/{s}.json').read_text())['records']
                   for s in ('train', 'development')], [])
    paths = sorted({r.get('estimated_model', r['model']) for r in records})
    model = mujoco.MjModel.from_xml_path(str(ROOT / 'reference/rocos-mujoco/model/aviator.xml'))
    reference = relative_geometry(model)
    del model
    registry = {}
    for path in paths:
        model = mujoco.MjModel.from_xml_path(path)
        key = geometry_features(relative_geometry(model), reference).tobytes()
        assert key not in registry or registry[key] == path
        registry[key] = path
        del model
        gc.collect()
    return registry


def prepare_cache(datasets, source, output, workers=3):
    registry = geometry_registry(source)
    observations = np.unique(np.concatenate([d[k] for d in datasets.values()
        for k in ('observations', 'next_observations') if k in d]), axis=0)
    if observations.shape[1] != 128:
        raise ValueError('Expected original128-dimensional observations')
    indices = {p: [] for p in registry.values()}
    for i, obs in enumerate(observations):
        key = obs[40:64].tobytes()
        if key not in registry:
            raise AssertionError('Unknown estimated installation in observation')
        indices[registry[key]].append(i)
    jobs = []
    for path, ids in indices.items():
        for start in range(0, len(ids), 1500):
            chosen = np.asarray(ids[start:start+1500], np.int64)
            jobs.append((path, chosen, observations[chosen]))
    features = np.empty((len(observations), COEFFICIENTS), np.float32)
    audits = []; finished = 0
    with mp.get_context('spawn').Pool(processes=workers, maxtasksperchild=1) as pool:
        for ids, coefficients, audit in pool.imap_unordered(feature_job, jobs, chunksize=1):
            features[ids] = coefficients; audits.append(audit); finished += len(ids)
            dump(output / 'status.json', dict(phase='geometry_preprocessing', states_ready=finished,
                states_total=len(observations), completed_chunks=len(audits), actor_updates=0))
            print(json.dumps(dict(event='geometry_chunk', states_ready=finished,
                states_total=len(observations), **audit)), flush=True)
    np.savez_compressed(output / 'geometry_cache.npz', observations=observations, coefficients=features)
    dump(output / 'geometry_audit.json', dict(passed=True, unique_observations=len(observations),
        estimated_models=sorted(registry.values()), current_state_only=True, action_acceptance_queried=False,
        max_clearance_error_m=max(a['max_clearance_error_m'] for a in audits),
        max_derivative_error_scaled=max(a['max_derivative_error_scaled'] for a in audits), chunks=audits))
    return observations, features


def action_features(coefficients, action):
    c = coefficients.reshape(-1, 2*PAIRS_PER_ARM, 5)
    delta = c[..., 2] * action[:, None, 0] + c[..., 3] * action[:, None, 1]
    result = torch.stack((c[..., 0], c[..., 1], delta, c[..., 0]+c[..., 1]+delta, c[..., 4]), dim=-1)
    return result.clamp(-20., 20.).reshape(len(action), -1)


class GeometricCritic(nn.Module):
    def __init__(self, base, enabled):
        super().__init__()
        self.base = base
        self.enabled = enabled
        # No RNG consumption; initial Q is exactly the saved original Q.
        self.geometry_weight = nn.Parameter(torch.zeros(256, COEFFICIENTS, device=base.mean.device))

    def forward(self, obs, action):
        raw = obs[..., :128]
        x = torch.cat(((raw-self.base.mean)/self.base.scale, action), dim=-1)
        extra = action_features(obs[..., 128:], action)
        if not self.enabled:
            extra = torch.zeros_like(extra)
        hidden = self.base.net[0](x) + F.linear(extra, self.geometry_weight)
        return self.base.net[1:](hidden)
