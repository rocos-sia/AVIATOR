"""Render the held-out evaluation results without pooling across unmatched runs."""

import argparse
import csv
import json
from collections import defaultdict
from pathlib import Path
from statistics import median


def load_csv(path):
    with path.open(newline="") as stream:
        return list(csv.DictReader(stream))


def text_number(value, scale=1, places=2):
    return f"{float(value) / scale:.{places}f}" if value != "" and value is not None else "—"


def compare_case(rows):
    complete = [r for r in rows if r["both_completed"] == "True"]
    timed = [r for r in complete if r["compute_saved_ms"] != ""]
    fallback = [int(r["fallback_steps_saved"]) for r in complete]
    metrics = [median(float(r[key]) for r in timed) if timed else None
               for key in ("p95_saved_ms", "p99_saved_ms", "compute_saved_ms")]
    return [len(complete), len(timed), sum(d > 0 for d in fallback),
            sum(d < 0 for d in fallback), median(fallback) if fallback else None, *metrics]


def render(root):
    protocol = json.loads((root / "protocol.json").read_text())
    status = json.loads((root / "status.json").read_text())
    episodes = load_csv(root / "episodes.csv")
    paired = load_csv(root / "paired.csv")
    scheduled = int(status["scheduled"])
    if protocol["smoke"] or status["phase"] != "completed" or len(episodes) != scheduled:
        raise ValueError("Formal evaluation is incomplete")

    cases = [r["case"] for r in protocol["cases"]]
    local_pairs = defaultdict(list)
    for row in paired:
        if row["reference"] == "original" and row["proposed"] == "local":
            local_pairs[row["case"]].append(row)
    seeds = protocol["seeds"]
    if any(len(local_pairs[case]) != len(seeds) for case in cases):
        raise ValueError("Missing local versus original pairs")
    comparisons = (("previous", "original"), ("previous", "local"), ("original", "local"))
    pairs_by_key = {(r["case"], int(r["seed"]), r["reference"], r["proposed"]): r for r in paired}
    if set(pairs_by_key) != {(case, seed, left, right) for case in cases for seed in seeds
                             for left, right in comparisons}:
        raise ValueError("Missing paired evaluations")

    names = {"previous": "沿用上一步", "original": "原输入", "local": "局部信息"}
    lines = [
        "# 闭链动作提议器留出复测",
        "",
        f"完成 {scheduled} 个评测回合，涵盖 {len(cases)} 个安装与轨迹组合。"
        f"学习组使用冻结种子 {', '.join(map(str, seeds))}，确定性基线在每个案例执行一次。",
        "",
        "| 案例 | 提议方式 | 种子 | 全程完成 | 首提议通过率 | 回退周期 | P95 ms | P99 ms | 计算 s | 审计违规 |",
        "|---|---|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for row in episodes:
        rate = text_number(row["first_pass_rate"], scale=.01)
        if rate != "—":
            rate += "%"
        lines.append("| " + " | ".join([
            row["case"], names[row["method"]], row["seed"] or "—",
            "是" if row["completed"] == "True" else row["termination"], rate, row["fallback_steps"],
            text_number(row["p95_ms"]), text_number(row["p99_ms"]),
            text_number(row["total_compute_ms"], scale=1000), row["audit_violations"],
        ]) + " |")
    lines.extend([
        "",
        "## 学习提议器相对沿用上一步",
        "",
        "同一案例共用一次基线回合。回退减少和耗时差值基于双方均走完的配对，正值表示学习组节省。",
        "",
        "| 提议方式 | 种子 | 完成回合 | 减少回退的案例 | 回退减少中位数 | P95 省 ms | P99 省 ms | 计算省 s |",
        "|---|---:|---:|---:|---:|---:|---:|---:|",
    ])
    for method in ("original", "local"):
        for seed in seeds:
            rows = [pairs_by_key[case, seed, "previous", method] for case in cases]
            effect = compare_case(rows)
            completed = sum(row["proposed_completed"] == "True" for row in rows)
            lines.append("| " + " | ".join([names[method], str(seed), f"{completed}/{len(cases)}",
                f"{effect[2]}/{effect[0]}", text_number(effect[4], places=1), text_number(effect[5]),
                text_number(effect[6]), text_number(effect[7], scale=1000)]) + " |")
    for method in ("original", "local"):
        groups = [[pairs_by_key[case, seed, "previous", method] for seed in seeds] for case in cases]
        all_seed_wins = sum(all(r["both_completed"] == "True" and int(r["fallback_steps_saved"]) > 0
                                for r in rows) for rows in groups)
        lines.extend(["", f"{names[method]}在 {all_seed_wins}/{len(cases)} 个案例上，"
                            "三个种子都全程完成且相对基线减少回退。", ""])
    lines.extend([
        "",
        "## 局部信息相对原输入",
        "",
        "下表按相同案例和种子计算原输入减去局部信息的差值。正值表示局部信息减少了回退或耗时。"
        "每个案例取有效配对的中位数。中途终止的回合计入完成率。",
        "",
        "| 案例 | 完成配对 | 可计时配对 | 回退减少的种子数 | 回退增加的种子数 | 少回退 | P95 省 ms | P99 省 ms | 计算省 s |",
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|",
    ])
    effects = {case: compare_case(local_pairs[case]) for case in cases}
    for case, row in effects.items():
        lines.append("| " + " | ".join([case, *map(str, row[:4]), text_number(row[4], places=1),
            text_number(row[5]), text_number(row[6]), text_number(row[7], scale=1000)]) + " |")
    positives = {case: row[7] for case, row in effects.items() if row[7] is not None and row[7] > 0}
    fewer = sum(row[4] is not None and row[4] > 0 for row in effects.values())
    lines.extend(["", f"按种子中位数，有 {fewer}/{len(cases)} 个案例减少回退，"
                       f"{len(positives)}/{len(cases)} 个案例减少完整任务计算时间。"])
    if positives:
        top = max(positives, key=positives.get)
        share = 100 * positives[top] / sum(positives.values())
        lines.append(f"贡献最大的案例是 `{top}`，占各案例正向节省时间之和的 {share:.1f}%。")
        remaining = [row[7] for case, row in effects.items() if case != top and row[7] is not None]
        lines.append(f"去掉这个案例后，{len(remaining)} 个可比较案例的净节省合计为 "
                     f"{sum(remaining)/1000:.2f} s。")
    lines.extend([
        "",
        "| 案例 | 种子 | 双方完成 | 少回退 | P95 省 ms | P99 省 ms | 计算省 s |",
        "|---|---:|---|---:|---:|---:|---:|",
    ])
    for case in cases:
        for seed in seeds:
            row = pairs_by_key[case, seed, "original", "local"]
            lines.append("| " + " | ".join([case, str(seed), "是" if row["both_completed"] == "True" else "否",
                row["fallback_steps_saved"] or "—", text_number(row["p95_saved_ms"]),
                text_number(row["p99_saved_ms"]), text_number(row["compute_saved_ms"], scale=1000)]) + " |")
    lines.extend(["", "全部三种比较的逐种子差值见 paired.csv。"])
    (root / "report.md").write_text("\n".join(lines) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    render(parser.parse_args().root)
