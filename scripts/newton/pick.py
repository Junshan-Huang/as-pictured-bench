"""Replay only arm references and gripper commands. Solve contacts at 500 Hz."""

import argparse
import json
import subprocess
import time
from pathlib import Path

import numpy as np
from as_pictured.newton.dynamics import DT, Dynamics
from as_pictured.newton.world import World
from scipy.interpolate import PchipInterpolator


def controls(episode):
    with (episode / "trace/session.jsonl").open() as f:
        events = [e for e in map(json.loads, f) if e["event"] in ("motion.begin", "motion.end")][:12]
    with (episode / "raw/poses.jsonl").open() as f:
        data = {}
        for s in map(json.loads, f):
            data[s["tick"]] = s["state"]["joints"]
            if s["tick"] > events[-1]["tick"] + 300:
                break
    arm = PchipInterpolator(np.array(list(data)) / 250, list(data.values()), extrapolate=False)
    vel = arm.derivative()
    width = 0.14
    targets = []
    for i in range(0, 12, 2):
        begin, end = events[i : i + 2]
        assert begin["event"] == "motion.begin" and end["event"] == "motion.end"
        cmd = begin["data"]
        a = begin["tick"] - (100 if i == 0 else 0)
        b = end["tick"] + 250 if i == 10 else min(end["tick"] + 100, events[i + 2]["tick"])
        for t in np.arange(2 * a, 2 * b) * DT:
            if cmd["tool"] == "gripper":
                target = cmd["points"][0][0]
                width += np.clip(target - width, -0.175 * DT, 0.175 * DT)
            targets.append(np.r_[arm(t), width / 2, width / 2, vel(t)])
    assert np.isfinite(targets).all()
    return np.asarray(targets)


def run(folder, episode, out, backend):
    targets = controls(episode)
    sim = Dynamics(folder)
    assert sim.world.slots[0] == "pen_holder-1-1"
    if backend:
        from camera import RTX, Camera

        w = World(folder)
        c = RTX(w) if backend == "rtx" else Camera(w, backend, 4)
        for _ in range(25):
            c.rgb()
    frames = [sim.snapshot()]
    costs = []
    images = []
    t0 = time.perf_counter()
    for i, target in enumerate(targets, 1):
        sim.q[:9] = target[:9]
        sim.qd[:7] = target[9:]
        sim.step()
        q = sim.snapshot()
        frames.append(q)
        if backend and i == round((len(images) + 1) / 30 / DT):
            w.place(q[:9], dict(zip(w.slots, q[9:].reshape(-1, 7), strict=True)))
            images.append(c.rgb())
            t1 = time.perf_counter()
            costs.append((t1 - t0) * 1000)
            t0 = t1
    q = np.asarray(frames)
    assert np.isfinite(q).all()
    print(
        "holder",
        q[0, 9:12],
        q[-1, 9:12],
        "lift mm",
        1000 * (q[:, 11].max() - q[0, 11]),
        "min opening",
        q[:, 7:9].sum(1).min(),
    )
    out.mkdir(exist_ok=True, parents=True)
    np.savez_compressed(out / "pick.npz", q=q, dt=DT, targets=targets)
    if backend:
        print(len(costs), "frames", 1000 / np.mean(costs), "fps", np.percentile(costs, [50, 95, 99, 100]))
        np.savetxt(out / "pick_ms.txt", costs)
        if backend == "rtx":
            c.viewer.close()
        with subprocess.Popen(
            [
                "ffmpeg",
                "-loglevel",
                "error",
                "-y",
                "-f",
                "rawvideo",
                "-s",
                "960x720",
                "-pix_fmt",
                "rgb24",
                "-r",
                "30",
                "-i",
                "-",
                "-c:v",
                "libx264",
                "-crf",
                "16",
                "-pix_fmt",
                "yuv420p",
                "-movflags",
                "+faststart",
                str(out / "pick.mp4"),
            ],
            stdin=subprocess.PIPE,
        ) as proc:
            for image in images:
                assert image.shape == (720, 960, 3)
                proc.stdin.write(image.tobytes())
        if proc.returncode:
            raise RuntimeError("encoding failed")


if __name__ == "__main__":
    a = argparse.ArgumentParser()
    a.add_argument("folder", type=Path)
    a.add_argument("episode", type=Path)
    a.add_argument("out", type=Path)
    a.add_argument("--backend", choices=["warp", "optix", "rtx"])
    args = a.parse_args()
    run(args.folder, args.episode, args.out, args.backend)
