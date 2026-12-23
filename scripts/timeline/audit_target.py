"""Validate serial target sessions and compare deterministic outputs across different hosts."""
import argparse
from collections import Counter
from dataclasses import asdict
import hashlib
import json
from pathlib import Path

from simple_rua.recording.host import lines
from simple_rua.recording.target import Camera, NS
from simple_rua.recording.trajectory import read_trajectory

from as_pictured.scoring import Scorer
from as_pictured.sources.organizeit import OrganizeItSource


def audit(run):
    trace = run / "trace"
    inv = json.loads((trace / "invocation.json").read_text())
    metadata = inv["metadata"]
    camera = Camera(**metadata["target_profile"]["camera"])
    period = NS // metadata["physics_hz"]
    limit = round(metadata["time_limit_s"] * NS)
    records = list(lines(trace / "session.jsonl"))
    spans = [e for e in records if e["event"].startswith("target.")]
    result = json.loads((run / "result.json").read_text())
    if not spans or spans[-1]["event"] not in ("target.finish", "target.timeout"):
        raise ValueError("Expected a completed T session")
    if result["status"] not in ("finished", "environment_terminated"):
        raise ValueError("Failed session")
    digest = hashlib.sha256()

    def include(data):
        digest.update(json.dumps(data, sort_keys=True, allow_nan=False).encode())
        digest.update(b"\n")

    costs = Counter()
    now = 0
    deliveries = {}
    for i, e in enumerate(spans, 1):
        data = e["data"]
        end = data["end_ns"]
        if (data["seq"] != i or data["start_ns"] != now or not now <= end <= limit or
                e["target_ns"] != end or e["tick"] != end // period):
            raise ValueError(f"Broken T coverage at {i}")
        kind = e["event"].removeprefix("target.")
        if kind == "camera" and end < limit:
            if end != data["ready_ns"] or data["available_ns"] > end:
                raise ValueError(f"Early delivery at {i}")
            deliveries[data["call"]] = data
        include([kind, data])
        costs[kind] += end-now
        now = end
    if (now == limit) != result["terminated"] or result["task_s"] != ((now+500)//1000)/1e6:
        raise ValueError("Wrong terminal time or termination status")

    frames = list(lines(run / "video/frames.jsonl"))
    entry = json.loads((run / "entry.json").read_text())
    scorer = Scorer.from_task(OrganizeItSource().task(inv["task"]).directory,
                              policy=entry.get("scoring_policy"),
                              time_limit_s=metadata["time_limit_s"], max_width=metadata["max_width"])
    samples = read_trajectory(trace / "trajectory.parquet")
    for i, (frame, (row, report)) in enumerate(zip(frames, samples, strict=True)):
        t = row["task_ns"]
        if (t != frame["target_ns"] or row["tick"] != t//period or
                t != (now if frame["terminal"] else camera.exposure(i))):
            raise ValueError(f"Clock mismatch at frame {i}")
        score = scorer.update(row["poses"], row, t/NS)
        if score.metrics != report["metrics"] or score.timed_out != report["terminated"] or score.success != report["success"]:
            raise ValueError(f"Score mismatch at frame {i}")
        row.pop("wall_ns")
        include(row)
    if (t != now or result["tick"] != row["tick"] or result["metrics"] != score.metrics
            or asdict(score) != json.loads((run / "final.json").read_text())):
        raise ValueError("Terminal score differs from final state")

    images = 0
    for event in records:
        if event["event"] != "observation":
            continue
        f = frames[event["frame"]]
        if f["tick"] != event["sampled_tick"] or f["mono_ns"] != event["sampled_ns"]:
            raise ValueError("Image and physical state differ")
        if event["id"]:
            d = deliveries.pop(event["id"])
            choice = camera.observe(d["start_ns"], event["min_tick"] * period)
            if (any(choice[k] != d[k] for k in choice) or choice["frame"] != f["frame"]
                    or choice["sample_ns"] != f["target_ns"] or event["target_ns"] < choice["ready_ns"]):
                raise ValueError(f"Camera causality failure at call {event['id']}")
        digest.update((run/"obs"/event["image"]).read_bytes())
        images += 1
    start, = [e["mono_ns"] for e in records if e["event"] == "agent.start"]
    return dict(run=run.name, h_seconds=(spans[-1]["mono_ns"]-start)/NS, target_ns=now,
                tick=row["tick"], frames=len(frames), observations=images, timeout=score.timed_out,
                costs_ns=dict(costs), digest=digest.hexdigest())


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", nargs="+", type=Path)
    parser.add_argument("--same", action="store_true", help="require identical T events, states, scores and PNGs")
    args = parser.parse_args()
    results = [audit(r) for r in args.runs]
    print(json.dumps(results, indent=2))
    if args.same and len({r["digest"] for r in results}) != 1:
        raise SystemExit("Target executions differ")
