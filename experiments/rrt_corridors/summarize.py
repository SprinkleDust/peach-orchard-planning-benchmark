import csv
import math
from collections import defaultdict
import sys


def quartiles(values):
    if not values:
        return [""] * 3
    values = sorted(values)
    result = []
    for probability in (0.5, 0.25, 0.75):
        position = probability * (len(values) - 1)
        lower = math.floor(position)
        upper = math.ceil(position)
        result.append(f"{values[lower] + (position - lower) * (values[upper] - values[lower]):.6f}")
    return result


with open(sys.argv[1], newline="") as handle:
    trials = list(csv.DictReader(handle))
groups = defaultdict(list)
for trial in trials:
    for task in ("all", trial["task"]):
        groups[trial["width_m"], task, trial["planner"]].append(trial)
assert (len(trials), len(groups)) in {(810, 36), (270, 12)}
assert len({(t["width_m"], t["task"], t["planner"], t["trial"]) for t in trials}) == len(trials)

metrics = ("runtime_ms", "success_runtime_ms", "failure_runtime_ms", "length_m", "cost_s")
writer = csv.writer(sys.stdout, lineterminator="\n")
writer.writerow(["width_m", "task", "planner", "attempts", "successes", "no_path",
                 "invalid_endpoints", "invalid_collision", "success_pct"] +
                [f"{metric}_{stat}" for metric in metrics for stat in ("median", "q1", "q3")])
for (width, task, planner), rows in sorted(groups.items()):
    assert len(rows) == (90 if task == "all" else 30)
    for task_name in {row["task"] for row in rows}:
        cases = [row for row in rows if row["task"] == task_name]
        assert sorted(int(row["trial"]) for row in cases) == list(range(1, 31))
        assert all(row["seed"] == (row["trial"] if planner == "RRT* variant" else "") for row in cases)
    successes = [row for row in rows if row["outcome"] == "success"]
    failures = [row for row in rows if row["outcome"] != "success"]
    categories = ("no_path", "invalid_endpoints", "invalid_collision")
    counts = [sum(row["outcome"] == category for row in failures) for category in categories]
    assert sum(counts) == len(failures)
    quantities = [(rows, "runtime_ms"), (successes, "runtime_ms"), (failures, "runtime_ms"),
                  (successes, "length_m"), (successes, "cost_s")]
    writer.writerow([width, task, planner, len(rows), len(successes), *counts,
                     f"{100 * len(successes) / len(rows):.6f}"] +
                    [stat for subset, metric in quantities
                     for stat in quartiles([float(row[metric]) for row in subset])])
