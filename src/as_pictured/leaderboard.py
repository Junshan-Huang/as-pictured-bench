"""Recompute each frame from private poses before aggregating pilot entries."""
import argparse
import csv
from dataclasses import asdict
import json
from pathlib import Path
from statistics import mean, median

from . import ROOT
from .agents import HARNESSES
from .scoring import CONFIG, Scorer, match_scores
from .sources.organizeit import OrganizeItSource, SET_B_DIGEST, SYMMETRIES
from .trajectory import samples


def read(path):
    return json.loads(path.read_text())


def aggregate_errors(rows, objects):
    """Give scenes equal weight and retain the pooled mean for comparison."""
    return dict(mean_position_error_mm=mean(r["mean_position_error_mm"] for r in rows),
                mean_rotation_error_deg=mean(r["mean_rotation_error_deg"] for r in rows),
                object_count=len(objects),
                object_weighted_mean_position_error_mm=mean(o["position_error_mm"] for o in objects),
                object_weighted_mean_rotation_error_deg=mean(o["rotation_error_deg"] for o in objects))


def review_agent_errors(run, agent, result, last, events):
    """Recognize only same-session shutdown messages after a verified terminal frame."""
    errors = [e for e in events if e["event"] == "agent.error"]
    if not errors:
        return 0
    if (len(errors) == 1 and result["status"] == "environment_terminated" and last["terminated"]
            and agent in HARNESSES and errors[0].get("source") == agent):
        err, end = errors[0], events[-1]
        adapter = HARNESSES[agent]
        with (run / "trace" / adapter.trace_name).open() as f:
            first = json.loads(next(f))["event"]
        if (end["event"] == "agent.exit" and end["code"] == result["exit_code"]
                and end["status"] == result["status"] and last["wall_ns"] < err["wall_ns"] <= end["wall_ns"]):
            if adapter.shutdown_warning(first, err.get("info", {}), end["code"]):
                return 1
    raise ValueError(f"Provider error requires review in {run}")


def audit(run, *, objects=None, rescore_dir=None, newton=False):
    meta = read(run / "entry.json")
    if "continuation" in meta:
        raise ValueError(f"Continuation excluded from scoring: {run}")
    if newton:
        if not meta.get("experimental") or meta.get("simulator") != "newton" or "target_profile" in meta:
            raise ValueError(f"Expected a Newton real-time experiment: {run}")
    elif meta.get("experimental"):
        raise ValueError(f"Experimental runs require a separate protocol: {run}")
    if meta.get("fixture"):
        raise ValueError(f"Fixture excluded from scoring: {run}")
    result = read(run / "result.json")
    # Earlier traces contain the complete poses, but only threshold-based metrics.
    legacy_metrics = "mean_position_error_mm" not in result["metrics"]
    # Archive compatibility for the first runs, before metadata was split out.
    recorded = meta["config"]
    legacy = recorded["object"].pop("half_turn_assets", [])
    legacy_stop = "end_condition" not in recorded["episode"]
    if legacy_stop:
        recorded["episode"]["end_condition"] = CONFIG["episode"]["end_condition"]
    if "asset_symmetries" in meta:
        snapshot = dict(symmetries=meta["asset_symmetries"])
    else:
        snapshot = dict(yaw_periods=meta.get("asset_yaw_periods", {key: 180 for key in legacy}))
    if recorded != CONFIG or result["task"] != meta["task"]:
        raise ValueError(f"Configuration or task mismatch in {run}")
    if result["status"] not in {"finished", "environment_terminated"}:
        raise ValueError(f"Invalid run status in {run}")
    if (result["status"] == "environment_terminated") != result["terminated"] or (
            not result["terminated"] and result["exit_code"] != 0):
        raise ValueError(f"Unexpected termination in {run}")
    if read(run / "sandbox.json")["exit_code"]:
        raise ValueError(f"Sandbox check failed in {run}")
    trace = run / "trace"
    invocation = read(trace / "invocation.json")
    if newton:
        settings = invocation["metadata"]
        yam = meta.get("robot") == "yam"
        renderer = "SensorCamera" if yam else "ViewerRTX"
        if (settings.get("simulator"), settings.get("renderer")) != ("newton", renderer):
            raise ValueError(f"Incorrect Newton renderer metadata in {run}")
        if yam != (settings.get("gripper") == "yam") or yam != (settings.get("pose_trace_version") == 3):
            raise ValueError(f"Inconsistent Newton robot and trajectory in {run}")
    if any(meta[k] != invocation[k] for k in ("agent", "model", "effort", "task")):
        raise ValueError(f"Wrong invocation in {run}")
    if "set_b" in meta and meta["set_b"] != SET_B_DIGEST:
        raise ValueError("Unknown Set B definition")
    directory = OrganizeItSource().task(meta["task"], set_b="set_b" in meta).directory
    width = invocation["metadata"]["max_width"]
    s = Scorer.from_task(directory, max_width=width)
    original = Scorer.from_task(directory, max_width=width, policy=meta.get("scoring_policy"), **snapshot)
    rules_changed = original.rules != s.rules or original.policy != s.policy
    revised = rules_changed or legacy_stop
    reports = []
    timeline = []
    seconds, qualities = [], []
    previous = None
    last_t = -1
    stopped = False
    version = invocation["metadata"].get("pose_trace_version", 1)
    if meta.get("trajectory") and not (trace / "trajectory.parquet").is_file():
        raise ValueError(f"Unfinished trajectory archive in {run}")
    for len_log, (row, m) in enumerate(samples(run, version), 1):
        if stopped:
            raise ValueError(f"Frames after environment termination in {run}")
        if len_log == 1 and row["tick"] != 0:
            raise ValueError(f"Missing initial pose in {run}")
        r = original.update(row["poses"], row, row["seconds"])
        recorded_metrics = r.metrics.copy()
        # Validate historical recordings under their original stop policy only.
        stopped = r.timed_out or (legacy_stop and r.success)
        if legacy_stop and r.success:
            recorded_metrics["t_stable_success"] = original.since + original.settle
        if legacy_metrics:
            del recorded_metrics["mean_position_error_mm"], recorded_metrics["mean_rotation_error_deg"]
        if (row["tick"] != m["tick"] or abs(row["seconds"]-m["task_s"]) > 1e-6 or
                m["metrics"] != recorded_metrics or m["success"] != r.success or
                m["terminated"] != stopped or row["seconds"] <= last_t):
            raise ValueError(f"Score mismatch in {run} at tick {row['tick']}")
        current = s.update(row["poses"], row, row["seconds"]) if rules_changed else r
        reports.append(current.metrics["placed"])
        seconds.append(row["seconds"])
        poses = row["poses"]
        qualities.append(qualities[-1] if poses == previous else s.layout_quality(poses))
        previous = poses
        if revised:
            timeline.append(dict(tick=row["tick"], seconds=row["seconds"], step=m["step"],
                                 success=current.success, timed_out=current.timed_out, **current.metrics))
        last_t = row["seconds"]
    if not reports:
        raise ValueError(f"Empty trace in {run}")
    final = asdict(r)
    final["metrics"] = recorded_metrics
    if legacy_stop and r.success:
        final["timed_out"] = False
    if legacy_metrics:
        for obj in final["objects"].values():
            del obj["position_error_mm"], obj["rotation_error_deg"]
    if final != read(run/"final.json") or any(
            result[k] != m[k] for k in ("tick", "metrics", "success", "task_s", "terminated")):
        raise ValueError(f"Invalid final score in {run}")
    scored_poses = row["poses"]
    scores = match_scores(seconds, qualities, s.limit)
    early_stop = legacy_stop and r.success and not r.timed_out
    reason = "Legacy automatic success stop" if early_stop else "Time limit" if r.timed_out else "Agent exit"
    if revised:
        dest = rescore_dir if rescore_dir is not None else run / "rescored"
        dest.mkdir(exist_ok=True)
        (dest/"score.json").write_text(json.dumps(dict(config=CONFIG, scoring_policy=s.policy,
            asset_symmetries=SYMMETRIES, **scores,
            frames_checked=len_log, scored_tick=m["tick"], reason=reason, legacy_early_stop=early_stop,
            **asdict(current)), indent=2))
        with (dest/"progress.jsonl").open("w") as stream:
            for sample in timeline:
                print(json.dumps(sample, separators=(",", ":")), file=stream)
    r = current
    positions = s.compare(scored_poses, position_only=True)
    if objects is not None:
        for slot, obj in r.objects.items():
            objects.append(dict(task=meta["task"], slot=slot, target=obj["target"],
                                rule=obj.get("rule", "pose"), score=obj.get("score"),
                                container=obj.get("container"), inside=obj.get("inside"),
                                container_upright=obj.get("container_upright"),
                                position_error_mm=obj["position_error_mm"],
                                rotation_error_deg=obj["rotation_error_deg"],
                                placed=obj["placed"], xy_mm=obj["xy_m"]*1000, z_mm=obj["z_m"]*1000,
                                tilt_deg=obj["tilt_deg"], check_yaw=obj["check_yaw"],
                                raw_yaw_deg=obj.get("raw_yaw_deg",obj["yaw_deg"]),
                                yaw_deg=obj["yaw_deg"], half_turn=bool(s.half_turn[s.slots.index(slot)])))
    events = [json.loads(x) for x in (trace/"session.jsonl").read_text().splitlines()]
    move = next((e["tick"]/invocation["metadata"]["physics_hz"] for e in events
                 if e["event"] == "motion.begin"), None)
    shutdown_warnings = review_agent_errors(run, meta["agent"], result, m, events)
    return dict(model=meta["model"], harness=meta["agent"], effort=meta["effort"],
                task=meta["task"], scoring_profile=s.policy["profile"], **scores,
                mean_position_error_mm=r.metrics["mean_position_error_mm"],
                mean_rotation_error_deg=r.metrics["mean_rotation_error_deg"],
                scored_tick=m["tick"], legacy_early_stop=early_stop,
                frames=len_log, initial=reports[0], peak=max(reports),
                positions=sum(o["placed"] for o in positions.values()),
                original_placed=result["metrics"]["placed"], original_success=int(result["success"]),
                rescored=revised,
                placed=reports[-1], total=r.metrics["total"], success=int(r.success),
                task_s=result["task_s"],
                paused_s=round(result["paused_s"],3), first_move_s=move, moves=result["step"], shutdown_warnings=shutdown_warnings,
                reason=reason, run=str(run))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("suite", type=Path)
    parser.add_argument("--split", default="organizeit_pilot3")
    args = parser.parse_args()
    out = args.suite.resolve()
    ids = (ROOT/"splits"/f"{args.split}.txt").read_text().split()
    runs = sorted(f.parent for f in out.glob("*/entry.json"))
    if sorted(read(d/"entry.json")["task"] for d in runs) != sorted(ids):
        raise ValueError("Require exactly one complete run per task")
    entries = [read(d/"entry.json") for d in runs]
    if len({(e["agent"], e["model"], e["effort"], e.get("version"), e["simple_rua"]) for e in entries}) != 1:
        raise ValueError("Mixed harness or model versions")
    launches = [read(d/"trace/invocation.json") for d in runs]
    if len({inv.get("image_delivery") for inv in launches}) != 1:
        raise ValueError("Mixed opening image delivery modes")
    physics = [inv["metadata"].get("contact_physics") for inv in launches]
    if any(settings != physics[0] for settings in physics):
        raise ValueError("Mixed contact physics across episodes")
    objects = []
    rows = [audit(d, objects=objects) for d in runs]
    for filename, data in [("episodes.csv",rows), ("objects.csv",objects)]:
        with (out/filename).open("w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=data[0].keys())
            w.writeheader()
            w.writerows(data)
    wins = sum(r["success"] for r in rows)
    summary = dict(entry=entries[0]["agent"], version=entries[0].get("version"),
                   model=entries[0]["model"], effort=entries[0]["effort"],
                   split=args.split, scored=entries[0]["agent"] != "scripted", n=len(rows),
                   **aggregate_errors(rows, objects),
                   **{key: mean(r[key] for r in rows) for key in ("final_match", "efficiency_score", "aps")},
                   successes=wins, success_rate=wins/len(rows),
                   original_successes=sum(r["original_success"] for r in rows),
                   original_object_acc=mean(r["original_placed"]/r["total"] for r in rows),
                   initial_object_acc=mean(r["initial"]/r["total"] for r in rows),
                   rescored_tasks=[r["task"] for r in rows if r["rescored"]],
                   legacy_early_stops=[r["task"] for r in rows if r["legacy_early_stop"]],
                   position_acc=mean(r["positions"]/r["total"] for r in rows),
                   object_acc=mean(r["placed"]/r["total"] for r in rows),
                   mean_elapsed_s=mean(r["task_s"] for r in rows),
                   median_elapsed_s=median(r["task_s"] for r in rows), cost_usd=None)
    if physics[0] is not None:
        summary["contact_physics"] = physics[0]
    if "image_delivery" in launches[0]:
        summary["image_delivery"] = launches[0]["image_delivery"]
    (out/"summary.json").write_text(json.dumps(summary, indent=2)+"\n")
    (out/"scoring.json").write_text(json.dumps(CONFIG, indent=2)+"\n")
    (out/"asset_symmetries.json").write_text(json.dumps(SYMMETRIES, indent=2)+"\n")
    print(summary)


if __name__ == "__main__":
    main()
