"""Train a categorical SAC proposer from random weights with a frozen ranker."""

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
from tools.gfr1_clearance_variants import use_projector
from tools.gfr1_remount_evaluate import ROOT, audit_motion, dump, sha
from tools.gfr3_demo_transitions import unpack_state
from tools.gfr4_common import require_memory_limit
from tools.gfr7_closed_loop_compare import GRID, PairedEnv, Proposer, run_case
from tools.gfr8_heldout_compare import check_cuda_exclusive, gpu_overlap


GAMMA = .995
ALPHA = .005
N_ACTIONS = len(GRID)
SEGMENT_STEPS = 32
DEVELOPMENT = ("development_00/traj_0000", "development_01/traj_0001")


def make_net():
    return nn.Sequential(nn.Linear(128, 256), nn.LayerNorm(256), nn.ReLU(),
                         nn.Linear(256, 256), nn.LayerNorm(256), nn.ReLU(),
                         nn.Linear(256, N_ACTIONS))


class Learner:
    def __init__(self, ranker, device):
        self.device = device
        self.mean = ranker.model.mean.detach()
        self.scale = ranker.model.scale.detach()
        self.actor = make_net().to(device)
        self.q1, self.q2 = make_net().to(device), make_net().to(device)
        self.t1, self.t2 = copy.deepcopy(self.q1), copy.deepcopy(self.q2)
        self.t1.requires_grad_(False)
        self.t2.requires_grad_(False)
        self.actor_opt = torch.optim.Adam(self.actor.parameters(), lr=3e-4)
        self.critic_opt = torch.optim.Adam([*self.q1.parameters(), *self.q2.parameters()], lr=3e-4)

    def normalize(self, obs):
        return (obs - self.mean) / self.scale

    def train_imitation(self, obs, action):
        loss = F.cross_entropy(self.actor(self.normalize(obs)), action)
        self.actor_opt.zero_grad(set_to_none=True)
        loss.backward()
        self.actor_opt.step()
        return float(loss.detach())

    def action(self, obs, deterministic=False, actor=None):
        actor = self.actor if actor is None else actor
        with torch.no_grad():
            logits = actor(self.normalize(torch.as_tensor(obs, device=self.device)))
            if deterministic:
                return int(logits.argmax().item())
            return int(torch.multinomial(logits.softmax(-1), 1).item())

    @torch.no_grad()
    def target(self, reward, terminal, successor):
        logp = self.actor(successor).log_softmax(-1)
        value = (logp.exp() * (torch.minimum(self.t1(successor), self.t2(successor)) - ALPHA * logp)).sum(-1)
        # Rewards are nonpositive. Maximum entropy bounds the soft continuation value.
        bound = ALPHA * math.log(N_ACTIONS) / (1 - GAMMA)
        return reward + GAMMA * torch.where(terminal, 0.0, value.clamp(max=bound))

    def update(self, obs, action, reward, terminal, successor, demo_obs, demo_act):
        obs, successor = self.normalize(obs), self.normalize(successor)
        targets = self.target(reward, terminal, successor)
        first, second = self.q1(obs), self.q2(obs)
        i = action[:, None]
        q_loss = F.smooth_l1_loss(first.gather(1, i)[:, 0], targets)
        q_loss = q_loss + F.smooth_l1_loss(second.gather(1, i)[:, 0], targets)
        with torch.no_grad():
            conservative_q = torch.minimum(first, second)
        logp = self.actor(obs).log_softmax(-1)
        sac = (logp.exp() * (ALPHA * logp - conservative_q)).sum(-1).mean()
        bc = F.cross_entropy(self.actor(self.normalize(demo_obs)), demo_act)
        loss = sac + .25 * bc
        if not torch.isfinite(q_loss + loss):
            raise RuntimeError("Nonfinite learner update")
        self.critic_opt.zero_grad(set_to_none=True)
        q_loss.backward()
        nn.utils.clip_grad_norm_([*self.q1.parameters(), *self.q2.parameters()], 5)
        self.critic_opt.step()
        self.actor_opt.zero_grad(set_to_none=True)
        loss.backward()
        nn.utils.clip_grad_norm_(self.actor.parameters(), 5)
        self.actor_opt.step()
        with torch.no_grad():
            for target, live in ((self.t1, self.q1), (self.t2, self.q2)):
                for a, b in zip(target.parameters(), live.parameters()):
                    a.lerp_(b, .005)
        return {"critic_loss": float(q_loss.detach()), "bc_loss": float(bc.detach()),
                "q_mean": float(conservative_q.mean()), "q_target_mean": float(targets.mean())}

    def save(self, path, interactions):
        torch.save(dict(interactions=interactions, actor=self.actor.state_dict(), q1=self.q1.state_dict(),
                        q2=self.q2.state_dict(), mean=self.mean.cpu(), scale=self.scale.cpu()), path)


def read_demonstrations(coverage, ranker, device):
    metadata = json.loads((coverage / "data/groups.json").read_text())
    groups = [g for g in metadata if g["split"] == "broad_fit"]
    indices = np.stack([np.arange(g["start"], g["start"] + N_ACTIONS) for g in groups])
    with np.load(coverage / "data/transitions.npz") as d:
        np.testing.assert_array_equal(d["actions"][indices], np.broadcast_to(GRID, (*indices.shape, 2)))
        observations = torch.tensor(d["observations"][indices], device=device)
        local = torch.tensor(d["local"][indices], device=device)
        feasible = torch.tensor(d["feasible"][indices], device=device, dtype=torch.bool)
    with torch.no_grad():
        logits = ranker.model(observations, ranker.grid.expand(len(groups), -1, -1), local)[..., 0]
        labels = logits.masked_fill(~feasible, -torch.inf).argmax(-1)
    good = feasible.any(-1)
    if not good.any():
        raise RuntimeError("No geometry-audited grid actions in training demonstrations")
    return (observations[good, 0], labels[good], groups,
            {"total_states": len(groups), "with_feasible_grid": int(good.sum()),
             "unfiltered_ranker_first_pass": int(feasible.gather(1, logits.argmax(-1)[:, None]).sum())})


def training_resets(groups, coverage, paired, train_records):
    records = {r["case"]: r for r in [*train_records, *json.loads((coverage / "new_records.json").read_text())]}
    resets = []
    all_files = set()
    for case in sorted({g["case"] for g in groups}):
        name = case.replace("/", "__") + ".npz"
        directory = paired / "demonstrations" if case.endswith("/traj_0000") else coverage / "teacher"
        path = directory / name
        all_files.add(path)
        indices = sorted({g["frame"] for g in groups if g["case"] == case})
        with np.load(path) as d:
            for i in indices:
                resets.append((records[case], d["states"][i].copy()))
    return resets, sorted(all_files)


def transition_cost(info, direct):
    beta = float(info["beta_executed"])
    extra = 0 if direct else int(info["actual_candidate_evaluations"])
    fell_back = not direct
    return int(fell_back) + .10 * min(extra, 10) + (1 - beta)


def run(a):
    require_memory_limit()
    os.sched_setaffinity(0, {a.cpu})
    torch.set_num_threads(1)
    torch.manual_seed(a.seed)
    rng = np.random.default_rng(a.seed)
    device = torch.device("cuda:0")
    if not torch.cuda.is_available():
        raise RuntimeError("CUDA required")
    out = a.output.resolve()
    out.mkdir(parents=True, exist_ok=False)
    checkpoint = a.coverage / "models/broad_local_seed11.pt"
    ranker = Proposer(checkpoint, "local", device)
    ranker.model.requires_grad_(False)
    learner = Learner(ranker, device)
    demo_obs, demo_act, groups, demo_summary = read_demonstrations(a.coverage, ranker, device)
    train_file, development_file = (a.source / f"dataset/{split}.json" for split in ("train", "development"))
    split_train = json.loads(train_file.read_text())["records"]
    development = {r["case"]: r for r in json.loads(development_file.read_text())["records"]}
    resets, demo_files = training_resets(groups, a.coverage, a.paired, split_train)
    frozen_files = [checkpoint, train_file, development_file, a.coverage / "new_records.json",
                    a.coverage / "data/groups.json", a.coverage / "data/transitions.npz", *demo_files]
    digests = {str(f): sha(f) for f in frozen_files}
    dump(out / "protocol.json", dict(seed=a.seed, device=torch.cuda.get_device_name(), smoke=a.smoke,
         initial_actor_and_critics="random initialization", ranker_checkpoint=str(checkpoint),
         ranker_role="frozen training-state teacher and closed-loop development baseline",
         behavior_cloning_updates=a.bc_steps, interaction_budget=a.steps,
         training_demo=demo_summary, reset_cases=sorted({r["case"] for r, _ in resets}),
         segment_steps=SEGMENT_STEPS, development_cases=DEVELOPMENT,
         action_grid=GRID, gamma=GAMMA, alpha=ALPHA, persistent_demo_weight=.25,
         feedback="negative measured fallback count proxy plus slowdown; additional -10 on task failure",
         exploration="15% frozen ranker proposals, 85% actor samples; replay records the proposed action",
         critic="discrete clipped double Q, bounded expected soft continuation, exact terminal masks",
         inputs_sha256=digests, source_sha256=sha(__file__)))

    def sample_demo():
        i = torch.randint(len(demo_act), (128,), device=device)
        return demo_obs[i], demo_act[i]

    dump(out / "status.json", dict(phase="distilling_frozen_ranker", environment_steps=0))
    learner.save(out / "random_initial.pt", 0)
    for _ in range(a.bc_steps):
        bc_loss = learner.train_imitation(*sample_demo())
    learner.save(out / "actor_000000.pt", 0)
    cloned = copy.deepcopy(learner.actor).eval().requires_grad_(False)
    data = ROOT / "hil-serl/data/aviator"
    env = PairedEnv(str(data / "manifold_phi_stale_pitch-10deg"), resets[0][0]["model"],
                    str(data / "trajectory_source"))
    obs = np.empty((a.steps, 128), dtype=np.float32)
    nxt = np.empty_like(obs)
    actions = np.empty(a.steps, dtype=np.int64)
    rewards = np.empty(a.steps, dtype=np.float32)
    terminals = np.empty(a.steps, dtype=bool)
    order = rng.permutation(len(resets))
    used = 0
    audit = None
    audit_model = None
    end_segment = True
    optimizer_metrics = {}
    counters = dict(fallbacks=0, task_failures=0, slowed=0, frozen_ranker_proposals=0)
    try:
        with use_projector("combined"), (out / "learning.jsonl").open("x", buffering=1) as sink:
            for i in range(a.steps):
                if end_segment:
                    if used and used % len(order) == 0:
                        order = rng.permutation(len(resets))
                    record, state = resets[order[used % len(order)]]
                    used += 1
                    env.method = "local"
                    env._model_records = [record]
                    env.reset(seed=a.seed, options={"trajectory_index": 0})
                    unpack_state(env, state)
                    if audit_model != record["true_model"]:
                        audit_model = record["true_model"]
                        audit = CollisionChecker(audit_model)
                    segment_step = 0
                obs[i] = env.last_policy_observation
                if rng.random() < .15:
                    with torch.inference_mode():
                        raw = ranker(env)
                    choice = int(np.flatnonzero(np.all(GRID == raw, axis=1))[0])
                    counters["frozen_ranker_proposals"] += 1
                else:
                    choice = learner.action(obs[i])
                    raw = GRID[choice]
                x, q = env._x.copy(), env._q.copy()
                result, direct, _ = env.checked_step(raw)
                successor, _, terminated, truncated, info = result
                beta = float(info["beta_executed"])
                if beta > 0:
                    verdict = audit_motion(env, audit, x, q)
                    if verdict["violations"]:
                        raise RuntimeError(f"Accepted-motion audit failed on {record['case']}: {verdict['violations']}")
                failure = (terminated or truncated) and info["termination"] != "end"
                reward = -transition_cost(info, direct) - (10 if failure else 0)
                nxt[i], actions[i], rewards[i], terminals[i] = successor, choice, reward, terminated or truncated
                counters["fallbacks"] += not direct
                counters["task_failures"] += failure
                counters["slowed"] += 0 < beta < 1
                segment_step += 1
                end_segment = terminals[i] or segment_step >= SEGMENT_STEPS
                if i + 1 >= min(128, a.steps):
                    indices = rng.integers(i + 1, size=128)
                    batch = [torch.as_tensor(v[indices], device=device) for v in (obs, actions, rewards, terminals, nxt)]
                    optimizer_metrics = learner.update(*batch, *sample_demo())
                if (i + 1) % 100 == 0 or i + 1 == a.steps:
                    row = dict(phase="sac_training", environment_steps=i + 1, imitation_loss_at_zero=bc_loss,
                               **counters, **optimizer_metrics)
                    sink.write(json.dumps(row) + "\n")
                    dump(out / "status.json", row)
        learner.save(out / f"actor_{a.steps:06d}.pt", a.steps)
        np.savez_compressed(out / "online_replay.npz", observations=obs, actions=actions,
                            rewards=rewards, terminals=terminals, next_observations=nxt)
        results = []
        for case in DEVELOPMENT[:1] if a.smoke else DEVELOPMENT:
            record = development[case]
            audit = CollisionChecker(record["true_model"])
            variants = (
                ("frozen_ranker", "local", ranker),
                ("imitation_only", "original", lambda e: GRID[learner.action(e.last_policy_observation, True, cloned)]),
                ("sac", "original", lambda e: GRID[learner.action(e.last_policy_observation, True)]),
            )
            with use_projector("combined"):
                for name, method, propose in variants:
                    dump(out / "status.json", dict(phase="development_evaluation",
                         environment_steps=a.steps, case=case, policy=name, completed_evaluations=len(results)))
                    run_case(env, audit, record, method, propose, None, max_steps=15)
                    other = check_cuda_exclusive()
                    started = time.time()
                    with (out / f"{case.replace('/', '__')}__{name}.jsonl").open("x") as steps:
                        row = run_case(env, audit, record, method, propose, steps, max_steps=24 if a.smoke else None)
                    other = sorted(set(other) | set(check_cuda_exclusive()) |
                                   set(gpu_overlap(a.monitor, started, time.time())))
                    if row["audit_violations"]:
                        raise RuntimeError(f"Development audit violation: {row['audit_violations']}")
                    results.append(dict(row, policy=name, other_cuda_pids=other))
                    dump(out / "development.json", results)
                    print(json.dumps(dict(policy=name, case=case, completed=row["completed"],
                          fallback_steps=row["fallback_steps"], cycle_ms=row["cycle_ms"])), flush=True)
        if any(sha(path) != digest for path, digest in digests.items()):
            raise RuntimeError("Frozen training artifact changed")
        dump(out / "status.json", dict(phase="completed", environment_steps=a.steps,
             evaluated=len(results), frozen_artifacts_verified=True, smoke=a.smoke, **counters))
    finally:
        env.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for path in ("coverage", "paired", "source", "output", "monitor"):
        parser.add_argument("--" + path, type=Path, required=path != "monitor")
    parser.add_argument("--seed", type=int, default=11)
    parser.add_argument("--cpu", type=int, default=10)
    parser.add_argument("--steps", type=int, default=2000)
    parser.add_argument("--bc-steps", type=int, default=1000)
    parser.add_argument("--smoke", action="store_true")
    a = parser.parse_args()
    if min(a.steps, a.bc_steps) <= 0:
        parser.error("Training budgets must be positive")
    try:
        run(a)
    except BaseException as error:
        if (a.output / "status.json").is_file():
            dump(a.output / "error.json", dict(error=repr(error)))
        raise
