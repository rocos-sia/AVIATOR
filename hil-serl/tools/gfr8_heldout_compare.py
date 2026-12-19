"""Serial paired evaluation of frozen GFR proposers on held-out tasks."""

import argparse
import csv
from datetime import datetime
import json
import os
from pathlib import Path
import subprocess
import time

import mujoco
import numpy as np
import torch

from tools.audit_static_collision import CollisionChecker
from tools.gfr1_clearance_variants import use_projector
from tools.gfr1_prepare_shared_remount import geometry_signature, trajectory_signature
from tools.gfr1_remount_evaluate import ROOT, RULES, dump, sha
from tools.gfr1_remount_pilot import initialize
from tools.gfr1_scheduler_benchmark import stats
from tools.gfr4_common import require_memory_limit
from tools.gfr7_closed_loop_compare import GRID, METHODS, PairedEnv, Proposer, previous_action, run_case


SEEDS = (11, 22, 33)
ALLOCATION = (("heldout_00", (0, 1)), ("heldout_01", (1, 2)), ("heldout_02", (2, 0)))
POLICIES = (("previous", None), *((method, seed) for seed in SEEDS for method in METHODS[1:]))
COMPARISONS = (("previous", "original"), ("previous", "local"), ("original", "local"))


def check_cuda_exclusive():
    output = subprocess.check_output(
        ["nvidia-smi", "-i", "0", "--query-compute-apps=pid", "--format=csv,noheader,nounits"],
        text=True,
    )
    return sorted({int(line) for line in output.splitlines() if line.strip()} - {os.getpid()})


def wait_for_free_gpu(output, status, quiet_seconds=0):
    quiet_until = time.monotonic() + quiet_seconds
    waiting = False
    while True:
        others = check_cuda_exclusive()
        now = time.monotonic()
        if others:
            quiet_until = now + 15
        elif now >= quiet_until:
            break
        dump(output / "status.json", dict(status, phase="waiting_for_gpu", other_cuda_pids=others))
        waiting = True
        time.sleep(2)
    if waiting:
        dump(output / "status.json", status)


def gpu_overlap(log, started, ended):
    if log is None:
        return []
    found = set()
    with log.open() as stream:
        for line in stream:
            timestamp, delimiter, pids = line.strip().partition(" compute_pids=")
            if delimiter and started <= datetime.fromisoformat(timestamp).timestamp() <= ended:
                found.update(int(pid) for pid in pids.split(",") if pid)
    return sorted(found - {os.getpid()})


def allocate_records(env, manifest, artifacts):
    source = json.loads(manifest.read_text())["records"]
    previous = {(r["case"].split("/")[0], Path(r["trajectory_path"]).stem): r for r in source}
    recorded_models = {r["case"].split("/")[0]: r["model"] for r in source}
    fit_protocol = json.loads((artifacts / "protocol.json").read_text())
    fit_paths = [Path(filename) for filename in fit_protocol["inputs"]
                 if "/trajs/rl_train/" in filename]
    fit_signatures = {trajectory_signature(path) for path in fit_paths}
    fit_manifest = manifest.with_name("train.json")
    fit_geometries = {r["geometry_signature"] for r in json.loads(fit_manifest.read_text())["records"]
                      if r["case"].split("/")[0] in fit_protocol["training_installations"]}
    base = Path(source[0]["trajectory_path"]).parent
    records = []
    for installation, trajectory_indices in ALLOCATION:
        model = recorded_models[installation]
        env._set_model(model)
        geometry = geometry_signature(env.fk.model)
        if geometry in fit_geometries:
            raise ValueError(f"Fitted installation appeared in held-out cases: {installation}")
        for index in trajectory_indices:
            path = base / f"traj_{index:04d}.npz"
            trajectory = trajectory_signature(path)
            if trajectory in fit_signatures:
                raise ValueError(f"Fitted trajectory appeared in held-out cases: {path}")
            record = previous.get((installation, path.stem))
            if record is None:
                record, = initialize(env, [path], [(installation, Path(model), 0.)])
            record = dict(record, true_model=model, estimated_model=model,
                          geometry_signature=geometry, trajectory_signature=trajectory)
            records.append(record)
    return records


def episode_row(row):
    return {
        "case": row["case"], "method": row["method"], "seed": row["seed"],
        "completed": row["completed"], "termination": row["termination"],
        "progress": row["progress"], "steps": row["steps"],
        "first_pass_rate": row["direct_steps"] / row["steps"] if row["steps"] else None,
        "fallback_steps": row["fallback_steps"], "fallback_candidate_evaluations": row["fallback_candidate_evaluations"],
        "p95_ms": row["cycle_ms"]["p95"] if row["cycle_ms"] else None,
        "p99_ms": row["cycle_ms"]["p99"] if row["cycle_ms"] else None,
        "total_compute_ms": row["total_compute_ms"], "slowed_steps": row["slowed_steps"],
        "audit_violations": len(row["audit_violations"]),
        "other_cuda_pids": row["other_cuda_pids"],
    }


def paired_rows(episodes):
    lookup = {(row["case"], row["method"], row["seed"]): row for row in episodes}
    pairs = []
    for case in dict.fromkeys(row["case"] for row in episodes):
        for seed in SEEDS:
            for reference, proposed in COMPARISONS:
                left = lookup.get((case, reference, None if reference == "previous" else seed))
                right = lookup.get((case, proposed, seed))
                if left is None or right is None:
                    continue
                both = left["completed"] and right["completed"]
                isolated = not (left["other_cuda_pids"] or right["other_cuda_pids"])
                pairs.append({
                    "case": case, "seed": seed, "reference": reference, "proposed": proposed,
                    "reference_completed": left["completed"], "proposed_completed": right["completed"],
                    "both_completed": both, "isolated_at_episode_boundaries": isolated,
                    "fallback_steps_saved": left["fallback_steps"] - right["fallback_steps"] if both else None,
                    "p95_saved_ms": left["cycle_ms"]["p95"] - right["cycle_ms"]["p95"] if both and isolated else None,
                    "p99_saved_ms": left["cycle_ms"]["p99"] - right["cycle_ms"]["p99"] if both and isolated else None,
                    "compute_saved_ms": left["total_compute_ms"] - right["total_compute_ms"] if both and isolated else None,
                })
    return pairs


def write_csv(path, rows):
    if rows:
        temporary = path.with_suffix(".tmp")
        with temporary.open("w", newline="") as sink:
            writer = csv.DictWriter(sink, fieldnames=rows[0])
            writer.writeheader()
            writer.writerows(rows)
        temporary.replace(path)


def write_report(out, episodes, total):
    rows = [episode_row(row) for row in episodes]
    paired = paired_rows(episodes)
    write_csv(out / "episodes.csv", rows)
    write_csv(out / "paired.csv", paired)
    by_policy = []
    for method, seed in POLICIES:
        group = [r for r in rows if (r["method"], r["seed"]) == (method, seed)]
        steps = sum(r["steps"] for r in group)
        fallbacks = sum(r["fallback_steps"] for r in group)
        by_policy.append(dict(method=method, seed=seed, episodes=len(group),
            completed=sum(r["completed"] for r in group), steps=steps, fallback_steps=fallbacks,
            first_pass_rate=(steps - fallbacks) / steps if steps else None,
            completed_p95_ms=stats([r["p95_ms"] for r in group if r["completed"] and not r["other_cuda_pids"]]),
            completed_p99_ms=stats([r["p99_ms"] for r in group if r["completed"] and not r["other_cuda_pids"]]),
            completed_compute_ms=sum(r["total_compute_ms"] for r in group if r["completed"] and not r["other_cuda_pids"])))
    local = [p for p in paired if p["reference"] == "original"]
    cases = {}
    for pair in local:
        cases.setdefault(pair["case"], []).append(pair)
    case_effect = []
    for case, pairs in cases.items():
        case_effect.append(dict(case=case, paired_seeds=len(pairs),
            both_completed=sum(p["both_completed"] for p in pairs),
            saved_fallbacks=[p["fallback_steps_saved"] for p in pairs],
            **{key: stats([p[key] for p in pairs if p[key] is not None])
               for key in ("p95_saved_ms", "p99_saved_ms", "compute_saved_ms")}))
    dump(out / "summary.json", dict(complete=len(episodes) == total, finished=len(episodes),
         scheduled=total, policy=by_policy, local_effect_by_case=case_effect))


def run(args):
    require_memory_limit()
    os.sched_setaffinity(0, {args.cpu})
    torch.set_num_threads(1)
    if not torch.cuda.is_available():
        raise RuntimeError("CUDA unavailable")
    source = json.loads(args.manifest.read_text())["records"]
    data = ROOT / "hil-serl/data/aviator"
    output = args.output.resolve()
    if args.resume:
        protocol = json.loads((output / "protocol.json").read_text())
        if protocol["smoke"] != args.smoke or protocol["cpu"] != args.cpu:
            raise ValueError("Resume parameters differ from the frozen protocol")
        if any(sha(path) != digest for path, digest in protocol["input_sha256"].items()):
            raise RuntimeError("Frozen inputs changed")
        rows = json.loads((output / "episodes.json").read_text()) if (output / "episodes.json").exists() else []
    else:
        output.mkdir(parents=True, exist_ok=False)
        protocol = None
        rows = []
    wait_for_free_gpu(output, dict(phase="resuming" if args.resume else "preparing",
                                  finished=len(rows), scheduled=(1 if args.smoke else len(ALLOCATION)*2)*len(POLICIES)),
                      quiet_seconds=15 if args.resume else 0)
    env = PairedEnv(str(data / "manifold_phi_stale_pitch-10deg"), source[0]["model"],
                    str(data / "trajectory_source"))
    checkpoints = {(method, seed): args.artifacts / "models" / f"broad_{method}_seed{seed}.pt"
                   for method, seed in POLICIES if seed is not None}
    try:
        records = protocol["cases"] if protocol else allocate_records(env, args.manifest, args.artifacts)
        if args.smoke and protocol is None:
            records = records[:1]
        inputs = [args.manifest, args.manifest.with_name("train.json"), args.artifacts / "protocol.json",
                  *checkpoints.values(), *(Path(record[key]) for record in records
                                           for key in ("model", "trajectory_path"))]
        hashes = {str(path): sha(path) for path in inputs}
        orders = {record["case"]: POLICIES[index:] + POLICIES[:index]
                  for index, record in enumerate(records)}
        if protocol:
            if hashes != protocol["input_sha256"]:
                raise ValueError("Resume artifacts differ from the frozen protocol")
            orders = protocol["orders"]
            dump(output / "resume.json", dict(started_from_episodes=len(rows), runner_sha256=sha(__file__)))
        else:
            dump(output / "protocol.json", dict(cases=records, orders=orders, seeds=SEEDS,
             methods=METHODS, grid=GRID, rules=RULES, cpu=args.cpu, gpu=torch.cuda.get_device_name(),
             mujoco=mujoco.__version__, torch=torch.__version__, smoke=args.smoke,
             scope="complete held-out paths and installations; common deterministic baseline per case",
             timing="one serial episode at a time, proposal through checked command and next observation",
             device_monitor=str(args.gpu_monitor) if args.gpu_monitor else None,
             gpu_overlap_rule="retry episode if another CUDA PID appears before, during, or immediately after timing",
             excluded_from_timing=["reset", "warmup", "independent audit", "logging"],
             comparisons="positive saved values favor the proposed method; every comparison paired by case",
             calibration="true model equals estimated model", input_sha256=hashes,
             source_sha256={str(path):sha(path) for path in [Path(__file__),
                 Path(__file__).with_name("gfr7_closed_loop_compare.py")]}))
        device = torch.device("cuda:0")
        proposers = {key: Proposer(path, key[0], device) for key, path in checkpoints.items()}
        proposers["previous", None] = previous_action
        finished = {(row["case"], row["method"], row["seed"]) for row in rows}
        total = len(records) * len(POLICIES)
        with torch.inference_mode(), use_projector("combined"):
            for record in records:
                audit = CollisionChecker(record["true_model"])
                for method, seed in orders[record["case"]]:
                    if (record["case"], method, seed) in finished:
                        continue
                    name = f"{record['case'].replace('/', '__')}__{method}"
                    if seed is not None:
                        name += f"__seed{seed}"
                    status = dict(phase="evaluating", case=record["case"],
                                  method=method, seed=seed, finished=len(rows), scheduled=total)
                    dump(output / "status.json", status)
                    proposer = proposers[method, seed]
                    attempt = 0
                    while True:
                        attempt += 1
                        trial = output / f"{name}.attempt{attempt}.jsonl"
                        if trial.exists():
                            continue
                        wait_for_free_gpu(output, status)
                        warmup = run_case(env, audit, record, method, proposer, None, max_steps=20)
                        if warmup["audit_violations"]:
                            print(f"Warmup audit violation for {name}: {warmup['audit_violations']}", flush=True)
                        wait_for_free_gpu(output, status)
                        started = time.time()
                        with trial.open("x") as sink:
                            row = run_case(env, audit, record, method, proposer, sink,
                                           max_steps=32 if args.smoke else None)
                        ended = time.time()
                        others = sorted(set(gpu_overlap(args.gpu_monitor, started, ended)) |
                                        set(check_cuda_exclusive()))
                        if not others:
                            trial.replace(output / f"{name}.jsonl")
                            break
                        print(json.dumps(dict(discarded=name, attempt=attempt, other_cuda_pids=others)), flush=True)
                    row.update(seed=seed, other_cuda_pids=others, attempts=attempt,
                               timed_run_started_s=started, timed_run_ended_s=ended)
                    rows.append(row)
                    dump(output / "episodes.json", rows)
                    write_report(output, rows, total)
                    print(json.dumps(episode_row(row)), flush=True)
        if any(sha(path) != digest for path, digest in hashes.items()):
            raise RuntimeError("Evaluation inputs changed")
        dump(output / "status.json", dict(phase="completed", finished=len(rows), scheduled=total,
             audit_violations=sum(len(r["audit_violations"]) for r in rows),
             episodes_with_other_cuda_pids=sum(bool(r["other_cuda_pids"]) for r in rows), smoke=args.smoke))
    finally:
        env.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("artifacts", "manifest", "output"):
        parser.add_argument("--" + name, type=Path, required=True)
    parser.add_argument("--cpu", type=int, default=10)
    parser.add_argument("--gpu-monitor", type=Path)
    parser.add_argument("--resume", action="store_true")
    parser.add_argument("--smoke", action="store_true")
    args = parser.parse_args()
    try:
        run(args)
    except BaseException as error:
        if (args.output / "status.json").exists():
            dump(args.output / "status.json", dict(phase="stopped_on_error", error=repr(error)))
        raise
