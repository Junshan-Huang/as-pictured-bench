"""Offline, serial target-time experiments on completed episodes. No agent code is executed."""
import json
from collections import Counter
from dataclasses import asdict, dataclass

from simple_rua.recording.host import session
from simple_rua.recording.target import Camera, NS, TargetClock


@dataclass(frozen=True)
class Protocol:
    camera: Camera = Camera()
    image_ns: int = 31_058_525  # Sol task 2 image delivery median, provisional

    def __post_init__(self):
        if self.image_ns < 0:
            raise ValueError("Negative image latency")


def extract(run):
    """Freeze H proxies once. Accept only serial action and observation dependencies."""
    with (run / "video/frames.jsonl").open() as f:
        zero = json.loads(next(f))["mono_ns"]
    trace = run / "trace"
    inv = json.loads((trace / "invocation.json").read_text())
    events = session(trace)
    start, = [r["mono_ns"] for r in events if r["event"] == "agent.start"]
    final = [r for r in events if r["event"] == "agent.submitted"]
    if any(r["event"] == "agent.exit" and r["status"] != "finished" for r in events):
        raise ValueError("Aborted or timed-out trace lacks a complete decision sequence")
    endings = final or [r for r in events if r["event"] == "agent.reaped" and r["code"] == 0]
    if len(endings) != 1:
        raise ValueError("Expected one submission or successful process exit")
    finish = endings[0]["mono_ns"]
    call = motion = None
    ends, spans = {}, []
    for r in events:
        k, data = r["event"], r.get("data", {})
        if k == "tool.begin":
            if call is not None:
                raise ValueError("Overlapping calls need explicit dependencies")
            call = r["id"]
        elif k == "tool.end":
            if call != r["id"] or motion:
                raise ValueError("Unmatched tool boundary")
            call = None
        elif k == "motion.begin":
            if motion or not call or data.get("call", call) != call:
                raise ValueError("Ambiguous motion")
            motion = r
        elif k == "motion.end":
            if not motion or motion["data"]["step"] != data["step"] or data.get("call", call) != call:
                raise ValueError("Unmatched motion")
            spans.append((motion["mono_ns"], r["mono_ns"], "motion",
                          dict(call=call, step=data["step"], tool=motion["data"]["tool"],
                               points=motion["data"]["points"], start_tick=motion["tick"],
                               plan_tick=motion["data"].get("plan_tick"),
                               plan_ns=motion["mono_ns"]-motion["data"]["plan_start_ns"],
                               ticks=r["tick"]-motion["tick"],
                               outcome=data["motion"])))
            ends[call] = r["tick"]
            motion = None
        elif k == "observation" and r["id"]:
            if r["id"] != call or r["min_tick"] != ends.get(call, 0):
                raise ValueError("Unknown observation dependency")
            spans.append((r["requested_ns"], r["copied_ns"], "camera", dict(call=call)))
            spans.append((r["copied_ns"], r.get("write_end_ns", r["mono_ns"]), "image", dict(call=call)))
    if motion or call:
        raise ValueError("Incomplete session")
    prev, tape = start, []
    for a, b, kind, attrs in sorted(spans, key=lambda x: x[0]) + [(finish, finish, "finish", {})]:
        if not prev <= a <= b:
            raise ValueError("Overlapping spans or events outside the agent window")
        tape.append(dict(kind=kind, h_start_ns=a-zero, h_end_ns=b-zero, delay_ns=a-prev, **attrs))
        prev = b
    meta = inv["metadata"]
    return dict(source=run.name, task=inv["task"], gripper=meta["gripper"], hz=meta["physics_hz"],
                enable_pcm=meta.get("contact_physics", {}).get("enable_pcm", True),
                limit_ns=round(meta["time_limit_s"]*NS), h_origin_ns=start-zero,
                finish=endings[0]["event"], latency_source="host_gap_proxy", tape=tape)


def replay(plan, protocol, world=None):
    """Each serial gap is a fixed input. Host execution speed never changes these inputs."""
    clock = TargetClock(plan["hz"], plan["limit_ns"])
    tick = clock.period
    camera = protocol.camera
    rows, budget, ends = [], Counter(), {}
    now = 0
    divergence = None
    for i, action in enumerate(plan["tape"]):
        kind = action["kind"]
        call = action.get("call")
        gap = clock.schedule((i, "delay"), action["delay_ns"], after=[i-1] if i else [])
        budget["delay"] += gap["end_ns"] - now
        now = gap["end_ns"]
        info = dict(index=i, kind=kind, call=call, h_start_ns=action["h_start_ns"],
                    h_end_ns=action["h_end_ns"], request_ns=now)
        if gap["timeout"]:
            rows.append(dict(info, kind="delay", start_ns=gap["start_ns"], end_ns=now, timeout=True))
            break
        if kind == "motion":
            aligned = clock.schedule((i, "grid"), 0, after=[(i, "delay")], align=True)
            start = aligned["end_ns"]
            budget["grid"] += start - now
            duration = action["ticks"] * tick
            info.update(step=action["step"], tool=action["tool"], recorded_outcome=action["outcome"])
            if world and start < clock.limit:
                plan_ns = action["plan_ns"]
                if not 0 <= plan_ns <= action["delay_ns"]:
                    raise ValueError("Planning outside the serial delay")
                info["plan_start_ns"] = now - plan_ns
                duration, info["outcome"] = world.move(action, now-plan_ns, start, clock.limit)
                if info["outcome"] != action["outcome"] and start + duration < clock.limit:
                    divergence = action["step"]
            span = clock.schedule(i, duration, after=[(i, "grid")])
            ends[call] = span["end_ns"]
        else:
            duration = 0
            if kind == "camera":
                frame = camera.observe(now, ends.get(call, 0))
                duration = frame.pop("ready_ns") - now
                if now + duration < clock.limit:
                    info.update(frame, sample_tick=frame["sample_ns"] // tick)
            elif kind == "image":
                duration = protocol.image_ns
            elif kind != "finish":
                raise ValueError(f"Unknown target event {kind}")
            span = clock.schedule(i, duration, after=[(i, "delay")])
        now = span["end_ns"]
        budget[kind] += now - span["start_ns"]
        rows.append(dict(info, **span, tick=now//tick))
        if span["timeout"] or divergence is not None:
            break
    if sum(budget.values()) != now or (not divergence and rows[-1]["kind"] != "finish" and now != clock.limit):
        raise ValueError("Inconsistent or incomplete target timeline")
    if world:
        world.until(now)
    summary = dict(source=plan["source"], mode="open_loop_physics" if world else "recorded_ticks",
                   protocol=asdict(protocol), latency_source=plan["latency_source"], budget_ns=dict(budget),
                   t_ns=now, tick=now//tick, s_ns=(now//tick)*tick, timeout=now == clock.limit, divergence_step=divergence)
    return rows, summary
