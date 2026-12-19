"""Pair previous-action and frozen action-ranking proposals in the GFR executor."""

import argparse
import itertools
import json
import os
from pathlib import Path
import platform
import time

import mujoco
import numpy as np
import torch

from tools.audit_static_collision import CollisionChecker
from tools.gfr1_clearance_variants import use_projector
from tools.gfr1_remount_evaluate import ROOT, RULES, EvaluationEnv, audit_motion, dump, sha
from tools.gfr1_scheduler_benchmark import stats
from tools.gfr1_shared_remount_env import SharedRemountEnv
from tools.gfr1_same_state_diagnosis import safe
from tools.gfr2_shared_env import SharedProposalEnv
from tools.gfr4_common import require_memory_limit
from tools.gfr6_coverage_data import local_features
from tools.gfr6_fit_controls import DiagnosticModel


METHODS = ("previous", "original", "local")
GRID = np.asarray(list(itertools.product(np.linspace(-1, 1, 5), repeat=2)), dtype=np.float32)
CASES = tuple(f"{installation}/traj_{path}" for installation in ("train_00", "train_06")
              for path in ("0040", "0041"))


class PairedEnv(SharedProposalEnv):
    """Use the original direct-first executor with each proposer in turn."""

    method = "previous"
    observation_lift = None
    capture_observation_lift = False

    def _lift(self, x, q, xdot, previous_n):
        result = super()._lift(x, q, xdot, previous_n)
        if self.capture_observation_lift:
            _, basis, correction, task, _ = result
            self.observation_lift = (correction + task, basis)
        return result

    def _get_obs(self):
        if self.method == "previous":
            return SharedRemountEnv._get_obs(self)
        self.capture_observation_lift = self.method == "local"
        try:
            return super()._get_obs()
        finally:
            self.capture_observation_lift = False

    def local_grid_features(self):
        h, basis = self.observation_lift
        velocity = h + (GRID.astype(float) * self.r_max) @ basis.T
        movement = self.dt * velocity
        lower = self._q - self.lookup.joint_lower.ravel()
        upper = self.lookup.joint_upper.ravel() - self._q
        scale = self.dt * self.qdot_max
        return np.column_stack((
            np.broadcast_to(h / self.qdot_max, velocity.shape),
            velocity / self.qdot_max,
            np.clip((lower + movement) / scale, -10, 10),
            np.clip((upper - movement) / scale, -10, 10),
        )).astype(np.float32)

    def checked_step(self, raw):
        return EvaluationEnv.action_step(self, raw, direct=True)


class Proposer:
    def __init__(self, checkpoint, method, device):
        saved = torch.load(checkpoint, map_location=device, weights_only=True)
        if saved["features"] != method or saved["coverage"] != "broad":
            raise ValueError(f"Unexpected checkpoint: {checkpoint}")
        self.model = DiagnosticModel(np.zeros(128), np.ones(128)).to(device)
        self.model.load_state_dict(saved["state_dict"])
        self.model.eval()
        self.device = device
        self.grid = torch.as_tensor(GRID, device=device)
        self.zero = torch.zeros((len(GRID), 56), device=device)
        self.method = method

    def __call__(self, env):
        observation = torch.as_tensor(env.last_policy_observation, device=self.device)
        observation = observation.expand(len(GRID), -1)
        features = (torch.as_tensor(env.local_grid_features(), device=self.device)
                    if self.method == "local" else self.zero)
        # item() synchronizes inference and includes the action transfer in timing.
        index = self.model(observation, self.grid, features)[:, 0].argmax().item()
        return GRID[index]


def previous_action(env):
    return np.clip(env._r_prev / env.r_max, -1.0, 1.0)


def run_case(env, audit, record, method, propose, sink, max_steps=None):
    env.method = method
    env.observation_lift = None
    env._model_records = [record]
    env.reset(seed=20261125, options={"trajectory_index": 0})
    np.testing.assert_array_equal(env._x, record["initial_x"])
    np.testing.assert_array_equal(env._q, record["initial_q"])
    np.testing.assert_array_equal(env._r_prev, [0, 0])
    if method == "local":
        h, basis = env.observation_lift
        limits = env.lookup.joint_lower.ravel(), env.lookup.joint_upper.ravel()
        reference = np.stack([
            local_features(h, basis, env._q - limits[0], limits[1] - env._q,
                           action, env.dt, env.r_max, env.qdot_max)
            for action in GRID
        ])
        np.testing.assert_allclose(env.local_grid_features(), reference, rtol=0, atol=1e-6)
    nominal_duration = (len(env._traj["x"]) - 1) * env.traj_dt
    budget = int(np.floor(RULES["simulation_duration_ratio_max"] * nominal_duration / env.dt + 1e-8))
    if max_steps is not None:
        budget = min(budget, max_steps)
    rows = []
    violations = []
    termination = "initialization_invalid"
    if record["valid"]:
        termination = "warmup_limit" if max_steps is not None else "simulation_duration_limit"
        for index in range(budget):
            old_x, old_q = env._x.copy(), env._q.copy()
            started = time.perf_counter_ns()
            raw = propose(env)
            proposed = time.perf_counter_ns()
            result, direct, first = env.checked_step(raw)
            ended = time.perf_counter_ns()
            _, _, terminated, truncated, info = result
            if direct is not bool(first["feasible"]):
                raise AssertionError("Direct acceptance disagrees with geometry check")
            beta = float(info["beta_executed"])
            verdict = audit_motion(env, audit, old_x, old_q) if beta > 0 else None
            if verdict is not None:
                violations.extend(verdict["violations"])
            row = {
                "case": record["case"], "method": method, "step": index, "action": raw,
                "cycle_ms": (ended - started) / 1e6, "proposal_ms": (proposed - started) / 1e6,
                "executor_ms": (ended - proposed) / 1e6, "direct_accepted": direct,
                "alternative_recovered": bool(info.get("alternative_recovered", False)),
                "fallback_candidate_evaluations": int(info["actual_candidate_evaluations"]) if not direct else 0,
                "first_rejection": env._json_safe_candidate(first) if not direct else None,
                "beta": beta, "progress": info["progress"], "termination": info["termination"],
                "swept_clearance_m": verdict["swept_clearance_m"] if verdict else None,
                "audit_violations": verdict["violations"] if verdict else [],
            }
            rows.append(row)
            if violations:
                termination = "audit_failed"
                break
            if terminated or truncated:
                termination = info["termination"]
                break
    # Retain the per-step record but keep serialization out of all measured cycles.
    if sink is not None:
        for row in rows:
            row["action"] = row["action"].tolist()
            sink.write(json.dumps(safe(row), allow_nan=False) + "\n")
        sink.flush()
    direct_count = sum(row["direct_accepted"] for row in rows)
    times = [row["cycle_ms"] for row in rows]
    return {
        "case": record["case"], "method": method, "termination": termination,
        "completed": termination == "end" and not violations,
        "audit_violations": violations, "progress": float(env._u / (len(env._traj["x"]) - 1)),
        "direct_steps": direct_count, "steps": len(rows), "fallback_steps": len(rows) - direct_count,
        "fallback_candidate_evaluations": sum(r["fallback_candidate_evaluations"] for r in rows),
        "alternative_recoveries": sum(r["alternative_recovered"] for r in rows),
        "slowed_steps": sum(0 < r["beta"] < 1 for r in rows),
        "cycle_ms": stats(times), "proposal_ms": stats([r["proposal_ms"] for r in rows]),
        "executor_ms": stats([r["executor_ms"] for r in rows]),
        "fallback_cycle_ms": stats([r["cycle_ms"] for r in rows if not r["direct_accepted"]]),
        "total_compute_ms": sum(times), "nominal_duration_s": nominal_duration,
        "simulated_duration_s": len(rows) * env.dt, "reference_5ms_exceeded": sum(t > 5 for t in times),
    }


def summarize(episodes):
    totals = {}
    for method in METHODS:
        rows = [row for row in episodes if row["method"] == method]
        count = sum(r["steps"] for r in rows)
        direct = sum(r["direct_steps"] for r in rows)
        totals[method] = {
            "episodes": len(rows), "completed": sum(r["completed"] for r in rows), "steps": count,
            "direct_rate": direct / count if count else None, "fallback_steps": count - direct,
            "slowed_steps": sum(r["slowed_steps"] for r in rows),
            "p95_median_ms": stats([r["cycle_ms"]["p95"] for r in rows if r["completed"]]),
            "proposal_p95_median_ms": stats([r["proposal_ms"]["p95"] for r in rows if r["completed"]]),
        }
    indexed = {(r["case"], r["method"]): r for r in episodes}
    comparisons = {}
    for method in METHODS[1:]:
        pairs = []
        for case in CASES:
            if (case, method) not in indexed or (case, "previous") not in indexed:
                continue
            baseline, learned = indexed[case, "previous"], indexed[case, method]
            both = baseline["completed"] and learned["completed"]
            pairs.append({
                "case": case, "both_completed": both,
                "p95_saved_ms": baseline["cycle_ms"]["p95"] - learned["cycle_ms"]["p95"] if both else None,
                "p99_saved_ms": baseline["cycle_ms"]["p99"] - learned["cycle_ms"]["p99"] if both else None,
                "task_compute_saved_ms": baseline["total_compute_ms"] - learned["total_compute_ms"] if both else None,
                "fallback_steps_saved": baseline["fallback_steps"] - learned["fallback_steps"] if both else None,
            })
        comparisons[method] = {
            "pairs": pairs, "both_completed": sum(p["both_completed"] for p in pairs),
            **{key: stats([pair[key] for pair in pairs if pair["both_completed"]])
               for key in ("p95_saved_ms", "p99_saved_ms", "task_compute_saved_ms", "fallback_steps_saved")},
        }
    return {"methods": totals, "paired_vs_previous": comparisons, "episodes": episodes}


def run(args):
    require_memory_limit()
    os.sched_setaffinity(0, {args.cpu})
    torch.set_num_threads(1)
    if not torch.cuda.is_available():
        raise RuntimeError("CUDA scoring requested but unavailable")
    device = torch.device("cuda:0")
    records_file = args.artifacts / "new_records.json"
    all_records = {record["case"]: record for record in json.loads(records_file.read_text())}
    records = [all_records[case] for case in CASES]
    checkpoints = {method: args.artifacts / "models" / f"broad_{method}_seed{args.seed}.pt"
                   for method in METHODS[1:]}
    inputs = [records_file, *checkpoints.values()]
    for record in records:
        inputs.extend(Path(record[key]) for key in ("model", "true_model", "trajectory_path"))
    hashes = {str(path): sha(path) for path in inputs}
    args.output.mkdir(parents=True, exist_ok=False)
    cases = records[:1] if args.smoke else records
    dump(args.output / "protocol.json", {
        "cases": cases, "methods": METHODS,
        "checkpoints": {method: str(path) for method, path in checkpoints.items()},
        "seed": args.seed, "rules": RULES, "smoke": args.smoke, "grid": GRID,
        "executor": "original direct beta=1 check; rejected proposals use combined QP/governor/recovery",
        "fallback_input": "original executor receives the rejected proposal",
        "timing": "proposal through checked command and next observation; excludes independent audit, reset and logging",
        "scope": "previously inspected trajectories 0040/0041, two installations, one seed, exact calibration",
        "local_feature_reuse": "reuse the current lift from observation generation; its cost is charged to that cycle",
        "cpu": args.cpu, "gpu": torch.cuda.get_device_name(), "torch": torch.__version__,
        "mujoco": mujoco.__version__, "platform": platform.platform(), "input_sha256": hashes,
        "source_sha256": {str(Path(__file__).resolve()): sha(__file__)},
    })
    data = ROOT / "hil-serl/data/aviator"
    env = PairedEnv(str(data / "manifold_phi_stale_pitch-10deg"), records[0]["model"],
                    str(data / "trajectory_source"))
    proposers = {"previous": previous_action, **{
        name: Proposer(path, name, device) for name, path in checkpoints.items()}}
    episodes = []
    try:
        with torch.inference_mode(), use_projector("combined"), (args.output / "steps.jsonl").open("x") as sink:
            for number, record in enumerate(cases):
                audit = CollisionChecker(record["true_model"])
                order = METHODS[number % len(METHODS):] + METHODS[:number % len(METHODS)]
                for method in order:
                    dump(args.output / "status.json", {
                        "phase": "evaluating", "case": record["case"], "method": method,
                        "finished_episodes": len(episodes), "total_episodes": len(cases) * len(METHODS),
                    })
                    warmup = run_case(env, audit, record, method, proposers[method], None, max_steps=20)
                    if warmup["audit_violations"]:
                        raise RuntimeError(f"Warmup audit failed: {warmup}")
                    row = run_case(env, audit, record, method, proposers[method], sink,
                                   max_steps=40 if args.smoke else None)
                    episodes.append(row)
                    dump(args.output / "episodes.json", episodes)
                    print(json.dumps(row), flush=True)
    finally:
        env.close()
    if any(sha(path) != value for path, value in hashes.items()):
        raise RuntimeError("Measured inputs changed")
    result = summarize(episodes)
    result["execution_completed"] = True
    result["smoke"] = args.smoke
    dump(args.output / "summary.json", result)
    dump(args.output / "status.json", {
        "phase": "completed", "finished_episodes": len(episodes), "total_episodes": len(cases) * len(METHODS),
        "audit_violations": sum(len(r["audit_violations"]) for r in episodes), "smoke": args.smoke,
    })


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--artifacts", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--cpu", type=int, required=True)
    parser.add_argument("--seed", type=int, default=11)
    parser.add_argument("--smoke", action="store_true")
    args = parser.parse_args()
    try:
        run(args)
    except BaseException as error:
        if (args.output / "protocol.json").exists():
            dump(args.output / "status.json", {"phase": "stopped_on_error", "error": repr(error)})
        raise
