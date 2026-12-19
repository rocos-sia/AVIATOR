"""Demo-replay SAC over frozen-ranker proposals with reject-and-stop execution."""

import argparse
import copy
import json
import math
import os
from pathlib import Path
import time

import numpy as np
import torch
from torch import nn
from torch.nn import functional as F

from tools.audit_static_collision import CollisionChecker
from tools.gfr1_direct_only_env import DirectOnlyEnv
from tools.gfr1_remount_evaluate import ROOT, audit_motion, dump, sha
from tools.gfr1_scheduler_benchmark import stats
from tools.gfr1_train_direct_only import install_guards
from tools.gfr3_demo_transitions import unpack_state
from tools.gfr4_common import require_memory_limit
from tools.gfr7_closed_loop_compare import GRID, PairedEnv, Proposer
from tools.gfr8_heldout_compare import check_cuda_exclusive, gpu_overlap
from tools.gfr9_ranker_sac_pilot import DEVELOPMENT


N_ACTIONS = len(GRID)
N_FEATURES = 128 + 14 + N_ACTIONS
GAMMA = .995
ALPHA = .005
REWARD_DIVISOR = 100.
KEEP_PRIOR = math.log(N_ACTIONS - 1)
MILESTONES = (10000, 20000, 40000)
POLICIES = ("frozen_ranker", "supervised", "sac")


class SingleCheckEnv(PairedEnv):
    """Reuse the local observations; use only DirectOnlyEnv for execution."""

    method = "local"
    checks_in_step = None

    def _candidate(self, *args, **kwargs):
        if self.checks_in_step is None:
            raise AssertionError("Candidate validation must belong to a direct step")
        self.checks_in_step += 1
        if self.checks_in_step != 1 or kwargs.get("structured") is not False:
            raise AssertionError("A second or structured candidate check was requested")
        return super()._candidate(*args, **kwargs)

    def step(self, raw):
        x, q, progress = self._x.copy(), self._q.copy(), self._u
        self.checks_in_step = 0
        try:
            obs, reward, terminated, truncated, info = DirectOnlyEnv.step(self, raw)
            if self.checks_in_step != 1 or any(info[k] for k in
                ("projection_calls", "governor_calls", "recovery_calls", "fallback_steps")):
                raise AssertionError("Direct execution contract violated")
            accepted = self._last_direct_accepted
            if accepted:
                if info["beta_executed"] != 1.:
                    raise AssertionError("A direct proposal must execute at full speed")
            else:
                if not terminated or truncated or info["termination"] != "direct_rejected":
                    raise AssertionError("Rejection must terminate the episode")
                np.testing.assert_array_equal(self._q, q)
                np.testing.assert_array_equal(self._x, x)
                if self._u != progress:
                    raise AssertionError("Rejected motion changed progress")
            return obs, reward / REWARD_DIVISOR, bool(terminated or truncated), info
        finally:
            self.checks_in_step = None


class FrozenCandidates(Proposer):
    @torch.no_grad()
    def scores(self, observations, local):
        return self.model(observations.unsqueeze(-2).expand(*observations.shape[:-1], N_ACTIONS, 128),
                          self.grid.expand(*observations.shape[:-1], N_ACTIONS, 2), local)[..., 0]

    def encode(self, env):
        obs = torch.as_tensor(env.last_policy_observation, device=self.device)
        local = torch.as_tensor(env.local_grid_features(), device=self.device)
        return torch.cat((obs, local[0, :14], self.scores(obs, local)))

    @torch.no_grad()
    def encode_demonstration(self, env, observations, states):
        # Regenerate the same analytic features from the audited preconditions.
        # No collision test, teacher policy, or transition replacement is needed.
        encoded = []
        for start in range(0, len(states), 128):
            stop = min(start + 128, len(states))
            local = []
            for state in states[start:stop]:
                u, x, q = state[0], state[1:3], state[3:17]
                n = state[17:45].reshape(14, 2) if state[52] else None
                env._q = q
                _, basis, h_e, h_x, _ = env._lift(x, q, env._path_state(u)[1], n)
                env.observation_lift = (h_e + h_x, basis)
                local.append(env.local_grid_features())
            obs = torch.as_tensor(observations[start:stop], device=self.device)
            local = torch.as_tensor(np.stack(local), device=self.device)
            encoded.append(torch.cat((obs, local[:, 0, :14], self.scores(obs, local)), dim=-1))
        return torch.cat(encoded)


def default_index(encoded):
    return encoded[..., -N_ACTIONS:].argmax(-1)


def make_net(device):
    return nn.Sequential(nn.Linear(N_FEATURES, 256), nn.LayerNorm(256), nn.ReLU(),
                         nn.Linear(256, 256), nn.LayerNorm(256), nn.ReLU(),
                         nn.Linear(256, N_ACTIONS)).to(device)


class Learner:
    def __init__(self, ranker):
        self.mean, self.scale = ranker.model.mean, ranker.model.scale
        device = ranker.device
        self.actor = make_net(device)
        self.supervised = copy.deepcopy(self.actor)
        self.q1, self.q2 = make_net(device), make_net(device)
        self.target1, self.target2 = (copy.deepcopy(q).requires_grad_(False) for q in (self.q1, self.q2))
        self.actor_opt = torch.optim.Adam(self.actor.parameters(), lr=3e-4)
        self.supervised_opt = torch.optim.Adam(self.supervised.parameters(), lr=3e-4)
        self.q_params = [*self.q1.parameters(), *self.q2.parameters()]
        self.q_opt = torch.optim.Adam(self.q_params, lr=3e-4)

    def inputs(self, state):
        obs = (state[..., :128] - self.mean) / self.scale
        h = state[..., 128:142].clamp(-5, 5)
        scores = torch.asinh(state[..., 142:]) / 3
        return torch.cat((obs, h, scores), dim=-1)

    def logits(self, model, state, inputs):
        keep = F.one_hot(default_index(state), N_ACTIONS)
        return model(inputs) + KEEP_PRIOR * keep

    @torch.no_grad()
    def choose(self, state, policy="sac", deterministic=False):
        if policy == "frozen_ranker":
            return int(default_index(state))
        model = self.supervised if policy == "supervised" else self.actor
        logits = self.logits(model, state, self.inputs(state))
        return int(logits.argmax()) if deterministic else int(torch.multinomial(logits.softmax(-1), 1))

    @torch.no_grad()
    def bellman_target(self, reward, terminal, successor):
        inputs = self.inputs(successor)
        logp = self.logits(self.actor, successor, inputs).log_softmax(-1)
        q = torch.minimum(self.target1(inputs), self.target2(inputs))
        value = (logp.exp() * (q - ALPHA * logp)).sum(-1)
        # The direct reward is at most remaining progress plus a single goal
        # bonus. Discounted maximum entropy gives a conservative soft bound.
        bound = 10. * (1. - successor[:, 39].clamp(0, 1)) + 1.
        bound = bound + ALPHA * math.log(N_ACTIONS) / (1. - GAMMA)
        return reward + GAMMA * torch.where(terminal, 0., torch.minimum(value, bound))

    def update(self, batch, demonstration):
        state, action, reward, terminal, successor = batch
        inputs = self.inputs(state)
        target = self.bellman_target(reward, terminal, successor)
        q1, q2 = self.q1(inputs), self.q2(inputs)
        first = q1.gather(1, action[:, None]).squeeze(1)
        second = q2.gather(1, action[:, None]).squeeze(1)
        critic_loss = F.smooth_l1_loss(first, target) + F.smooth_l1_loss(second, target)
        conservative_q = torch.minimum(q1, q2).detach()
        logp = self.logits(self.actor, state, inputs).log_softmax(-1)
        actor_loss = (logp.exp() * (ALPHA * logp - conservative_q)).sum(-1).mean()
        demo_state, demo_action = demonstration[:2]
        bc_loss = F.cross_entropy(self.logits(self.supervised, demo_state, self.inputs(demo_state)), demo_action)
        if not torch.isfinite(critic_loss + actor_loss + bc_loss):
            raise RuntimeError("Nonfinite optimization loss")
        for opt, loss, params in ((self.q_opt, critic_loss, self.q_params),
                                  (self.actor_opt, actor_loss, self.actor.parameters()),
                                  (self.supervised_opt, bc_loss, self.supervised.parameters())):
            opt.zero_grad(set_to_none=True)
            loss.backward()
            nn.utils.clip_grad_norm_(params, 5)
            opt.step()
        with torch.no_grad():
            for target_net, live in ((self.target1, self.q1), (self.target2, self.q2)):
                for a, b in zip(target_net.parameters(), live.parameters()):
                    a.lerp_(b, .005)
            failed = terminal & (reward < -9.)
            ended = terminal & (reward > 0.)
            measured = {}
            for name, mask in (("failure", failed), ("goal", ended)):
                if mask.any():
                    measured[name + "_q_mean"] = float(torch.minimum(first, second)[mask].mean())
                    measured[name + "_target_mean"] = float(target[mask].mean())
        return dict(critic_loss=float(critic_loss.detach()), sac_actor_loss=float(actor_loss.detach()),
                    supervised_loss=float(bc_loss.detach()), **measured)

    def save(self, path, step, updates):
        modules = {key: getattr(self, key).state_dict()
                   for key in ("actor", "supervised", "q1", "q2", "target1", "target2")}
        optimizers = {key: getattr(self, key).state_dict()
                      for key in ("actor_opt", "supervised_opt", "q_opt")}
        temporary = path.with_suffix(".tmp")
        torch.save(dict(environment_steps=step, gradient_updates=updates, mean=self.mean, scale=self.scale,
                        modules=modules, optimizers=optimizers), temporary)
        temporary.replace(path)


def grid_labels(raw):
    matches = np.all(raw[:, None] == GRID[None], axis=-1)
    return matches.any(1), matches.argmax(1)


def reset_case(env, record, seed):
    env._model_records = [record]
    env.reset(seed=seed, options={"trajectory_index": 0})
    np.testing.assert_array_equal(env._x, record["initial_x"])
    np.testing.assert_array_equal(env._q, record["initial_q"])


def load_demonstrations(env, ranker, train, manifest, status):
    pieces, resets = [], {}
    input_count = skipped = 0
    for number, item in enumerate(sorted(manifest, key=lambda row: row["case"])):
        if not item["passed"] or sha(item["file"]) != item["transition_sha256"]:
            raise RuntimeError(f"Unaudited or changed teacher data: {item['file']}")
        record = train[item["case"]]
        reset_case(env, record, 11)
        with np.load(item["file"]) as d:
            obs, actions, rewards, nxt, done, states, critical = (
                d[k] for k in ("observations", "actions", "rewards", "next_observations",
                               "terminals", "states", "critical"))
        terminal = done.astype(bool)
        if len(obs) != item["transitions"] or terminal.sum() != 1 or not terminal[-1]:
            raise AssertionError("Expected complete ordered audited teacher episodes")
        np.testing.assert_array_equal(nxt[:-1], obs[1:])
        matches, labels = grid_labels(actions)
        input_count += len(obs)
        skipped += int((~matches).sum())
        state = ranker.encode_demonstration(env, obs, states)
        unpack_state(env, states[0])
        torch.testing.assert_close(state[0], ranker.encode(env), atol=3e-4, rtol=1e-5)
        if int(default_index(state[0])) != int(default_index(ranker.encode(env))):
            raise AssertionError("Offline default proposal does not match the live ranker")
        successor = torch.roll(state, shifts=-1, dims=0)
        successor[-1] = 0.
        successor[-1, :128] = torch.as_tensor(nxt[-1], device=ranker.device)
        others = (labels.astype(np.int64), rewards.astype(np.float32), terminal)
        pieces.append(tuple(z[matches] for z in (state, *(torch.as_tensor(x, device=ranker.device)
                                                        for x in others), successor)))
        resets[item["case"]] = (states, critical)
        dump(status, dict(phase="encoding_teacher_replay", environment_steps=0,
                          encoded_trajectories=number + 1, total_trajectories=len(manifest)))
    demo = tuple(torch.cat(p, dim=0) for p in zip(*pieces))
    return demo, resets, dict(audited_transitions=input_count,
                              omitted_off_grid=skipped, stored_transitions=len(demo[0]),
                              stored_goal_transitions=int(demo[3].sum()))


class Replay:
    def __init__(self, demo, capacity):
        self.demo = demo
        self.device = demo[0].device
        self.online = tuple(torch.empty((capacity, *v.shape[1:]), dtype=v.dtype, device=self.device) for v in demo)
        self.demo_goals = torch.where(demo[3] & (demo[2] > 0))[0]
        self.failures = []
        self.goals = []

    def add(self, index, state, action, reward, terminal, successor):
        for dst, value in zip(self.online, (state, action, reward, terminal, successor)):
            dst[index] = value
        if terminal:
            (self.failures if reward < 0 else self.goals).append(index)

    def _indices(self, count, population, quotas):
        sampled = []
        for pool, quota in quotas:
            if len(pool):
                pool = torch.as_tensor(pool, dtype=torch.int64, device=self.device)
                sampled.append(pool[torch.randint(len(pool), (quota,), device=self.device)])
                count -= quota
        sampled.append(torch.randint(population, (count,), device=self.device))
        return torch.cat(sampled)

    def sample(self, count):
        demo = self._indices(128, len(self.demo[0]), ((self.demo_goals, 8),))
        online = self._indices(128, count, ((self.failures, 16), (self.goals, 8)))
        demonstration = tuple(v[demo] for v in self.demo)
        return tuple(torch.cat((d, v[online]), dim=0) for d, v in zip(demonstration, self.online)), demonstration


def rejection_preflight(env, ranker, coverage, train, resets):
    """Recheck an already labeled bad grid proposal on its exact training state."""
    groups = json.loads((coverage / "data/groups.json").read_text())
    with np.load(coverage / "data/transitions.npz") as d:
        for g in groups:
            if g["split"] not in ("narrow_fit", "broad_fit") or g["case"] not in resets:
                continue
            labels = d["feasible"][g["start"]:g["start"] + N_ACTIONS]
            failures = np.flatnonzero(labels == 0)
            feasible = np.flatnonzero(labels != 0)
            if not len(failures) or not len(feasible):
                continue
            reset_case(env, train[g["case"]], 11)
            state = resets[g["case"]][0][g["frame"]]
            unpack_state(env, state)
            encoded = ranker.encode(env)
            if not torch.isfinite(encoded).all():
                raise RuntimeError("Nonfinite frozen features")
            _, reward, terminal, info = env.step(GRID[failures[0]])
            if not terminal or info["termination"] != "direct_rejected" or reward >= -9:
                raise AssertionError("Known invalid proposal did not terminate")
            if abs(float(info["reward"]) / REWARD_DIVISOR - reward) > 1e-9:
                raise AssertionError("Direct reward changed")
            unpack_state(env, state)
            x, q = env._x.copy(), env._q.copy()
            _, _, _, info = env.step(GRID[feasible[0]])
            if info["beta_executed"] != 1:
                raise AssertionError("Known valid proposal did not directly execute")
            audit = CollisionChecker(train[g["case"]]["true_model"])
            check_accepted(env, audit, x, q)
            return dict(case=g["case"], frame=g["frame"], valid_test=True, rejected_test=True,
                        candidate_checks_per_step=1, correction_calls=0)
    raise RuntimeError("No audited mixed-feasibility probe found")


def check_accepted(env, audit, x, q):
    verdict = audit_motion(env, audit, x, q)
    if verdict["violations"]:
        raise RuntimeError(f"Accepted motion failed independent audit: {verdict['violations']}")
    return verdict


def evaluate(env, ranker, learner, record, policy, seed, monitor, smoke):
    reset_case(env, record, seed)
    audit = CollisionChecker(record["true_model"])
    duration = (len(env._traj["x"]) - 1) * env.traj_dt
    budget = int(round(duration / env.dt))
    elapsed, picks = [], []
    end = "smoke_limit" if smoke else "duration_limit"
    conflicts = check_cuda_exclusive()
    started = time.time()
    with torch.inference_mode():
        for _ in range(min(budget, 16) if smoke else budget):
            x, q = env._x.copy(), env._q.copy()
            tick = time.perf_counter_ns()
            state = ranker.encode(env)
            action = learner.choose(state, policy, deterministic=True)
            _, _, done, info = env.step(GRID[action])
            elapsed.append((time.perf_counter_ns() - tick) / 1e6)
            picks.append((action, int(default_index(state))))
            if info["beta_executed"] > 0:
                check_accepted(env, audit, x, q)
            if done:
                end = info["termination"]
                break
    conflicts = sorted(set(conflicts) | set(check_cuda_exclusive()) |
                       set(gpu_overlap(monitor, started, time.time())))
    return dict(case=record["case"], policy=policy, completed=end == "end", termination=end,
                progress=float(env._u / (len(env._traj["x"]) - 1)), steps=len(elapsed),
                refused=int(end == "direct_rejected"),
                first_refusal_step=len(elapsed) if end == "direct_rejected" else None,
                switches=sum(a != b for a, b in picks), candidate_checks=len(elapsed),
                projection_calls=0, governor_calls=0, recovery_calls=0, fallback_steps=0,
                audit_violations=0, cycle_ms=stats(elapsed), total_compute_ms=sum(elapsed),
                other_cuda_pids=conflicts)


def save_evaluation(out, step, results):
    pairs = []
    for case in dict.fromkeys(r["case"] for r in results):
        values = {r["policy"]: r for r in results if r["case"] == case}
        if "sac" not in values:
            continue
        for reference in ("frozen_ranker", "supervised"):
            if reference not in values:
                continue
            old, new = values[reference], values["sac"]
            completed_pair = old["completed"] and new["completed"]
            pairs.append(dict(case=case, reference=reference, completed_pair=completed_pair,
                 sac_progress_minus_reference=new["progress"] - old["progress"],
                 p95_saved_ms=old["cycle_ms"]["p95"] - new["cycle_ms"]["p95"] if completed_pair else None,
                 p99_saved_ms=old["cycle_ms"]["p99"] - new["cycle_ms"]["p99"] if completed_pair else None,
                 compute_saved_ms=old["total_compute_ms"] - new["total_compute_ms"] if completed_pair else None,
                 other_cuda_pids=sorted(set(old["other_cuda_pids"] + new["other_cuda_pids"]))))
    dump(out / f"development_{step:06d}.json", dict(environment_steps=step, results=results, paired=pairs))


def run(a):
    require_memory_limit()
    os.sched_setaffinity(0, {a.cpu})
    torch.set_num_threads(1)
    torch.manual_seed(a.seed)
    rng = np.random.default_rng(a.seed)
    if not torch.cuda.is_available():
        raise RuntimeError("CUDA required")
    install_guards()
    device = torch.device("cuda:0")
    out = a.output.resolve()
    out.mkdir(parents=True, exist_ok=False)
    status = out / "status.json"
    dump(status, dict(phase="initializing", environment_steps=0, budget=a.steps))
    train_file, dev_file = (a.source / f"dataset/{split}.json" for split in ("train", "development"))
    train = {r["case"]: r for r in json.loads(train_file.read_text())["records"]}
    dev = {r["case"]: r for r in json.loads(dev_file.read_text())["records"]}
    checkpoint = a.coverage / "models/broad_local_seed11.pt"
    demo_manifest = a.demonstrations / "episodes.json"
    demo_gate = a.demonstrations / "gate.json"
    manifest = json.loads(demo_manifest.read_text())
    if not json.loads(demo_gate.read_text())["passed"]:
        raise RuntimeError("Teacher audit gate did not pass")
    monitored_files = [checkpoint, demo_manifest, demo_gate, train_file, dev_file,
                       a.coverage / "data/groups.json", a.coverage / "data/transitions.npz"]
    monitored_files += [Path(row["file"]) for row in manifest]
    monitored_files += [Path(r[key]) for r in [*(train[item["case"]] for item in manifest),
                                                *(dev[c] for c in DEVELOPMENT)]
                        for key in ("model", "true_model", "trajectory_path")]
    digests = {str(p): sha(p) for p in set(monitored_files)}
    ranker = FrozenCandidates(checkpoint, "local", device)
    ranker.model.requires_grad_(False)
    learner = Learner(ranker)
    data = ROOT / "hil-serl/data/aviator"
    model = train[manifest[0]["case"]]["model"]
    env = SingleCheckEnv(str(data / "manifold_phi_stale_pitch-10deg"),
                         model, str(data / "trajectory_source"))
    milestones = [a.steps] if a.smoke else list(MILESTONES)
    try:
        learner.save(out / "checkpoint_000000.pt", 0, 0)
        demo, resets, counts = load_demonstrations(env, ranker, train, manifest, status)
        preflight = rejection_preflight(env, ranker, a.coverage, train, resets)
        dump(out / "preflight.json", preflight)
        dump(out / "protocol.json", dict(device=torch.cuda.get_device_name(), seed=a.seed, smoke=a.smoke,
             environment_step_budget=a.steps, milestones=milestones, initial_weights="random actor and critics",
             frozen_ranker=str(checkpoint), demo=counts, demo_batch=128, online_batch=128,
             terminal_replay_quotas=dict(online_failure=16, online_goal=8, teacher_goal=8),
             role="default is frozen argmax; action is one exact grid candidate; all arms share the grid",
             fixed_keep_logit_prior=KEEP_PRIOR,
             features="128 observation, 14 local lift, 25 frozen scores, plus explicit keep prior",
             optimizer="discrete SAC only; a separate equal-update supervised control learns from the same demo batches",
             reward="audited DirectOnlyEnv reward divided by 100; same semantics in demo and online replay",
             gamma=GAMMA, alpha=ALPHA, direct_candidate_checks=1, correction_calls_allowed=0,
             training_resets=dict(source="audited training installation/trajectory states",
                 original_start_probability=.25, half_other_resets_critical=True, segment_horizon=64,
                 segment_limit_bootstraps=True, installation_block_steps=256),
             development_cases=DEVELOPMENT, heldout_used=False, inputs_sha256=digests,
             source_sha256=sha(__file__)))
        replay = Replay(demo, a.steps)
        cases = sorted(resets)
        case_order = rng.permutation(cases)
        audit = None
        audit_model = None
        reset = True
        updates = 0
        counters = dict(rejected_terminations=0, reached_end=0, full_start_completions=0,
                        switches=0, accepted_steps=0)
        metrics = {}
        with (out / "learning.jsonl").open("x", buffering=1) as log:
            for index in range(a.steps):
                if reset:
                    block = index // 256
                    if block % len(cases) == 0 and (index % 256 == 0):
                        case_order = rng.permutation(cases)
                    case = case_order[block % len(cases)]
                    record = train[case]
                    reset_case(env, record, a.seed)
                    if audit_model != record["true_model"]:
                        audit_model = record["true_model"]
                        audit = CollisionChecker(audit_model)
                    states, critical = resets[case]
                    full = rng.random() < .25
                    horizon = None if full else 64
                    if not full:
                        eligible = np.flatnonzero(critical)
                        frame = (int(rng.choice(eligible)) if len(eligible) and rng.random() < .5
                                 else int(rng.integers(len(states))))
                        unpack_state(env, states[frame])
                    state = ranker.encode(env)
                    segment_step = 0
                action = learner.choose(state)
                counters["switches"] += action != int(default_index(state))
                x, q = env._x.copy(), env._q.copy()
                next_obs, reward, terminal, info = env.step(GRID[action])
                if info["beta_executed"] > 0.:
                    check_accepted(env, audit, x, q)
                    counters["accepted_steps"] += 1
                if terminal:
                    successor = torch.zeros_like(state)
                    successor[:128] = torch.as_tensor(next_obs, device=device)
                else:
                    successor = ranker.encode(env)
                replay.add(index, state, action, reward, terminal, successor)
                rejected = info["termination"] == "direct_rejected"
                ended = info["termination"] == "end"
                counters["rejected_terminations"] += rejected
                counters["reached_end"] += ended
                counters["full_start_completions"] += ended and full
                segment_step += 1
                reset = terminal or (horizon is not None and segment_step >= horizon)
                state = successor
                step = index + 1
                if step >= min(128, a.steps):
                    metrics = learner.update(*replay.sample(step))
                    updates += 1
                if step % 250 == 0 or step in milestones:
                    report = dict(phase="sac_training", environment_steps=step, budget=a.steps,
                                  gradient_updates=updates, projection_calls=0, recovery_calls=0,
                                  governor_calls=0, **counters, **metrics)
                    log.write(json.dumps(report) + "\n")
                    dump(status, report)
                if step not in milestones:
                    continue
                learner.save(out / f"checkpoint_{step:06d}.pt", step, updates)
                results = []
                for case in DEVELOPMENT[:1] if a.smoke else DEVELOPMENT:
                    for policy in POLICIES:
                        dump(status, dict(phase="development_evaluation", environment_steps=step,
                             budget=a.steps, case=case, policy=policy, finished_evaluations=len(results)))
                        row = evaluate(env, ranker, learner, dev[case], policy, a.seed, a.monitor, a.smoke)
                        results.append(row)
                        save_evaluation(out, step, results)
                        print(json.dumps(row), flush=True)
                # Evaluation resets the shared simulator. Start a fresh training
                # segment at the next interaction; saved transitions remain valid.
                reset = True
        if any(sha(path) != digest for path, digest in digests.items()):
            raise RuntimeError("Frozen inputs changed")
        dump(status, dict(phase="completed", environment_steps=a.steps, budget=a.steps, smoke=a.smoke,
                          evaluated_milestones=milestones, frozen_artifacts_verified=True, **counters))
    finally:
        env.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for path in ("coverage", "demonstrations", "source", "output", "monitor"):
        parser.add_argument("--" + path, type=Path, required=path != "monitor")
    parser.add_argument("--seed", type=int, default=11)
    parser.add_argument("--cpu", type=int, default=10)
    parser.add_argument("--steps", type=int, default=40000)
    parser.add_argument("--smoke", action="store_true")
    args = parser.parse_args()
    if args.steps < 1 or (not args.smoke and args.steps != MILESTONES[-1]):
        parser.error("The formal budget is 40000 environment interactions")
    try:
        run(args)
    except BaseException as error:
        if (args.output / "status.json").exists():
            prior = json.loads((args.output / "status.json").read_text())
            dump(args.output / "status.json", dict(prior, phase="stopped_on_error", error=repr(error)))
        raise
