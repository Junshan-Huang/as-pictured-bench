"""Recompute APS from an exported review and the compact eight-scene archives."""
import argparse
import csv
import json
from pathlib import Path
from statistics import mean
import tomllib

import pyarrow.parquet as pq

from as_pictured.scoring import Scorer, match_scores
from as_pictured.sources.organizeit import OrganizeItSource, assets_for, scoring_policy


def build_scorers(rules, split):
    scorers = {}
    used = set()
    for task in OrganizeItSource().tasks(split):
        items = json.loads((task.directory / "tidy.json").read_text())["items"]
        assets = assets_for(task.directory, items, symmetries={})
        for key, asset in assets.items():
            used.add(key)
            # The review replaces even the dataset's implicit free yaw. Preserve
            # the original quaternion fast path for the equivalent Z-only case.
            free_z = rules[key] == [dict(axis="z", angle_deg="free")]
            asset.update(yaw_sensitive=not free_z, symmetries=[] if free_z else rules[key])
        scorers[task.task_id] = Scorer(items, assets, policy=scoring_policy(task.task_id))
    if used != rules.keys():
        raise ValueError("Review inventory does not match this split")
    return scorers


def score(root, row, scorer):
    run = root / row["host"] / row["model"] / Path(row["run"]).name
    entry = json.loads((run / "entry.json").read_text())
    if (entry["task"] != row["task"] or entry["model"] != row["model"] or
            entry["config"]["episode"]["time_limit_s"] != scorer.limit):
        raise ValueError(f"Episode metadata mismatch in {run}")
    times, qualities = [], []
    previous = None
    with pq.ParquetFile(run / "trace/trajectory.parquet", page_checksum_verification=True) as trace:
        for batch in trace.iter_batches(batch_size=256, columns=["frame", "task_ns", "poses"], use_threads=False):
            for sample in batch.to_pylist():
                if sample["frame"] != len(times):
                    raise ValueError(f"Missing or unordered frame in {run}")
                poses = sample["poses"]
                times.append(sample["task_ns"] / 1e9)
                qualities.append(qualities[-1] if poses == previous else scorer.layout_quality(poses))
                previous = poses
    if not times or len(times) != int(row["frames"]) or abs(times[-1] - float(row["task_s"])) > 1e-6:
        raise ValueError(f"Incomplete trajectory in {run}")
    return match_scores(times, qualities, scorer.limit)


def write(path, rows):
    with path.open("x", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("review", type=Path, help="Exported orientations.toml")
    parser.add_argument("archives", type=Path, nargs="+", help="Batch directories containing combined.csv")
    parser.add_argument("--out", type=Path, required=True, help="New directory")
    parser.add_argument("--split", default="organizeit_candidate8")
    args = parser.parse_args()
    source = args.review.read_text()
    scorers = build_scorers(tomllib.loads(source)["orientation_overrides"], args.split)
    batches = {}
    for root in args.archives:
        with (root / "combined.csv").open() as f:
            for row in csv.DictReader(f):
                batches.setdefault(row["model"], []).append((root, row))
    if not batches or any(sorted(r["task"] for _, r in rows) != sorted(scorers) for rows in batches.values()):
        raise ValueError("Expected each model to cover the split exactly once")
    args.out.mkdir(parents=True, exist_ok=False)
    (args.out / "orientations.toml").write_text(source)
    scenes, ranking = [], []
    for model, rows in batches.items():
        results = []
        for root, row in rows:
            task = row["task"]
            scores = score(root, row, scorers[task])
            scenes.append(dict(model=model, task=task, run=row["run"], **scores))
            results.append(scores)
            print(model, task, scores["aps"], flush=True)
        ranking.append(dict(model=model, **{k: mean(r[k] for r in results) for k in results[0]}))
    write(args.out / "scenes.csv", scenes)
    write(args.out / "ranking.csv", sorted(ranking, key=lambda row: -row["aps"]))


if __name__ == "__main__":
    main()
