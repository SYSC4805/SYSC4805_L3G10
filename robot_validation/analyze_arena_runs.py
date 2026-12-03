from pathlib import Path
import csv
import json
from statistics import mean

source = Path(__file__).resolve().parents[1] / "unit_testing_result/arena_runs_2026-12-03.csv"
with source.open(newline="") as stream:
    rows = list(csv.DictReader(stream))
assert len(rows) == 5
cubes = [int(r["cubes_cleared"]) for r in rows]
seconds = [float(r["runtime_s"]) for r in rows]
penalties = [5 * int(r["small_contacts"]) + 10 * int(r["strong_contacts"]) for r in rows]
print(json.dumps({
    "runs": len(rows),
    "mean_cubes": mean(cubes),
    "contact_adjusted_cubes": [c - p for c, p in zip(cubes, penalties)],
    "mean_contact_adjusted_cubes": mean(c - p for c, p in zip(cubes, penalties)),
    "mean_runtime_s": mean(seconds),
    "runs_at_most_300s": sum(t <= 300 for t in seconds),
    "runs_within_290_plus_minus_1s": sum(289 <= t <= 291 for t in seconds),
    "contact_free_runs": sum(p == 0 for p in penalties),
    "resets": sum(int(r["resets"]) for r in rows),
    "reported_recoveries": sum(int(r["recoveries"]) for r in rows)
}, indent=2))
