"""Build a target-time tape or replay a frozen one. Outputs must be new directories."""
import argparse
from bisect import bisect_right
import gzip
import json
from pathlib import Path
import threading
import time

from as_pictured.target import Protocol, extract, replay
from simple_rua.recording.host import lines
from simple_rua.recording.target import Camera, NS

PAUSE_TICKS = 250


class World:
    """Single owner of the Panda clock. Save state at every virtual exposure."""
    def __init__(self, plan, camera, stream, pause_ms):
        from as_pictured.env import AsPictured, OrganizeItSource
        from simple_rua_envs.panda.physics import Physics, PHYSICS_HZ
        if plan["hz"] != PHYSICS_HZ:
            raise ValueError("Recorded physics rate differs from the installed Panda")
        # Previously saved tapes used the SAPIEN default (PCM on).
        env = AsPictured.load(OrganizeItSource().task(plan["task"]).directory,
                              enable_pcm=plan.get("enable_pcm", True))
        self.physics = Physics(env, plan["gripper"], self, None, threading.Event())
        self.period = NS // PHYSICS_HZ
        self.camera, self.stream = camera, stream
        self.frame = 0
        self.pause_ms = pause_ms
        self.pauses = 0
        self.retreats = []

    def send(self, event):
        if event.kind == "motion.backtrack":
            self.retreats.append(dict(tick=event.tick, **event.data))

    def until(self, ns):
        if ns < self.physics.tick * self.period:
            raise ValueError("Cannot rewind physics")
        while self.camera.exposure(self.frame) <= ns:
            stamp = self.camera.exposure(self.frame)
            self.advance(stamp // self.period)
            state = self.physics.snapshot()
            print(json.dumps(dict(frame=self.frame, sample_ns=stamp, **state),
                             separators=(",", ":"), allow_nan=False), file=self.stream)
            self.frame += 1
        self.advance(ns // self.period)

    def advance(self, tick):
        p = self.physics
        with p.lock:
            while p.tick < tick:
                p.advance()
                if self.pause_ms and p.tick % PAUSE_TICKS == 0:
                    time.sleep(self.pause_ms / 1000)
                    self.pauses += 1

    def submit(self, action, snapshot):
        tool, points = action["tool"], action["points"]
        args = dict(width=points[0][0]) if tool == "gripper" else dict(points=points)
        return self.physics.submit(tool, args, snapshot=snapshot)

    def move(self, action, plan_start, start, limit):
        self.until(plan_start)
        snapshot = self.physics.planning_state()
        self.until(start)
        req = self.submit(action, snapshot)
        while "result" not in req and (self.physics.tick+1)*self.period <= limit:
            self.until((self.physics.tick+1)*self.period)
        if "result" not in req:
            return limit-start, "timeout"
        result = req["result"]
        return result.end_tick*self.period-start, result.motion


def verify_original(run, plan, world):
    """Replay at the recorded S ticks and check each raw pose, including both fingers."""
    from simple_rua.recording.trajectory import read_trajectory

    motions = [a for a in plan["tape"] if a["kind"] == "motion"]
    if any(a["plan_tick"] is None for a in motions):
        frames = lines(run/"video/frames.jsonl")
        zero = next(frames)["mono_ns"]
        completed = [b-zero for f in frames for _, b in f["host"]["advances"]]
        for a in motions:
            if a["plan_tick"] is None:
                a["plan_tick"] = bisect_right(completed, a["h_start_ns"]-a["plan_ns"])
    queue = iter((tick, phase, a) for a in motions
                 for phase, tick in (("plan", a["plan_tick"]), ("submit", a["start_tick"])))
    event = next(queue, None)
    snapshot = None
    p = world.physics
    count = 0
    for row, _ in read_trajectory(run/"trace/trajectory.parquet"):
        while event and event[0] < row["tick"]:
            tick, phase, action = event
            world.advance(tick)
            if phase == "plan":
                snapshot = p.planning_state()
            else:
                world.submit(action, snapshot)
            event = next(queue, None)
        world.advance(row["tick"])
        state = p.snapshot()
        q = row["state"]["joints"] + row["state"]["finger_joints"]
        if q != state["q"] or row["poses"] != state["poses"]:
            raise ValueError(f"State mismatch at frame {count}, tick {p.tick}, step {p.step}")
        count += 1
    if event or p.job or not count:
        raise ValueError("Source trace ends before all motions are replayed")
    return dict(mode="verify_original", source=run.name, frames=count, tick=p.tick, motions=p.step)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path, help="completed run or previously frozen plan.json")
    parser.add_argument("output", type=Path)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--physics", action="store_true")
    mode.add_argument("--verify-original", action="store_true", help="check original S against trajectory.parquet")
    parser.add_argument("--host-pause-ms", type=int, default=0, help="inject a host stall per 250 ticks")
    parser.add_argument("--image-ns", type=int, default=Protocol.image_ns)
    parser.add_argument("--camera-hz", type=int, default=30)
    parser.add_argument("--latency-ms", type=int, default=10)
    parser.add_argument("--max-age-ms", type=int, default=100)
    args = parser.parse_args()
    if args.host_pause_ms < 0 or args.host_pause_ms and not args.physics:
        parser.error("Use non-negative host stalls with --physics")
    if args.verify_original and not args.source.is_dir():
        parser.error("Original verification requires a run directory")
    plan = extract(args.source) if args.source.is_dir() else json.loads(args.source.read_text())
    camera = Camera(args.camera_hz, args.latency_ms*1_000_000, args.max_age_ms*1_000_000)
    protocol = Protocol(camera, args.image_ns)
    out = args.output
    out.mkdir(parents=True)
    (out/"plan.json").write_text(json.dumps(plan, indent=2))
    if args.verify_original:
        world = World(plan, camera, None, 0)
        start = time.monotonic_ns()
        summary = verify_original(args.source, plan, world)
        summary.update(replay_h_ns=time.monotonic_ns()-start, retreats=world.retreats)
        (out/"summary.json").write_text(json.dumps(summary, indent=2))
        print(summary)
        return
    if args.physics:
        with gzip.open(out/"frames.jsonl.gz", "xt", compresslevel=1) as frames:
            world = World(plan, camera, frames, args.host_pause_ms)
            start = time.monotonic_ns()
            rows, summary = replay(plan, protocol, world)
            summary.update(replay_h_ns=time.monotonic_ns()-start, frames=world.frame,
                           injected_pauses=world.pauses, pause_ms=args.host_pause_ms, retreats=world.retreats)
    else:
        rows, summary = replay(plan, protocol)
    with (out/"target.jsonl").open("x") as stream:
        for row in rows:
            print(json.dumps(row), file=stream)
    (out/"summary.json").write_text(json.dumps(summary, indent=2))
    print(json.dumps(summary, indent=2))
    if summary["divergence_step"]:
        raise SystemExit(f"Motion outcome changed at step {summary['divergence_step']}. Replan required.")


if __name__ == "__main__":
    main()
