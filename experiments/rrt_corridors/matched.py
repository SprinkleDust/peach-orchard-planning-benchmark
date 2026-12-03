"""Summarize path metrics on trials that all three planners passed."""
import csv
from collections import defaultdict
from statistics import median
import sys


groups = defaultdict(dict)
with open(sys.argv[1], newline="") as handle:
    for row in csv.DictReader(handle):
        groups[row["width_m"], row["task"], row["trial"]][row["planner"]] = row

planners = ("A*", "IFS-A*", "RRT* variant")
assert len(groups) == 270 and all(set(group) == set(planners) for group in groups.values())
matched = defaultdict(list)
for (width, task, _), rows in groups.items():
    matched[width, task]
    if all(row["outcome"] == "success" for row in rows.values()):
        matched[width, task].append(rows)

writer = csv.writer(sys.stdout, lineterminator="\n")
writer.writerow(["width_m", "task", "joint_successes", "planner", "length_m_median", "cost_s_median"])
for (width, task), rows in sorted(matched.items()):
    for planner in planners:
        metrics = [f"{median(float(row[planner][metric]) for row in rows):.6f}" if rows else ""
                   for metric in ("length_m", "cost_s")]
        writer.writerow([width, task, len(rows), planner, *metrics])
