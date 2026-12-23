"""Independent Newton dynamics probes. No recorded object poses are applied after reset."""

import argparse
import json
import time
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation
from as_pictured.newton.dynamics import DT, Dynamics

from as_pictured.scoring import Scorer
from as_pictured.sources.organizeit import OrganizeItSource


def check(folder, out, seconds):
    from as_pictured.newton.set_b import verify_export
    scene = json.loads((folder / "scene.json").read_text())
    task = OrganizeItSource().task(folder.name, set_b="set_b" in scene)
    if "set_b" in scene:
        verify_export(task.directory, scene)
    scorer = Scorer.from_task(task.directory)
    for which in ["start", "goal"]:
        sim = Dynamics(folder)
        w = sim.world
        w.place(w.meta["home"], w.meta[which])
        frames = [sim.snapshot()]
        t = time.perf_counter()
        for _ in range(int(seconds / DT)):
            sim.step()
            frames.append(sim.snapshot())
        elapsed = time.perf_counter() - t
        a = np.array(frames)
        assert np.isfinite(a).all()
        poses = a[:, 9:].reshape(len(a), -1, 7)

        def scores(p, slots=w.slots):
            return scorer.compare(dict(zip(slots, p[:, [0, 1, 2, 6, 3, 4, 5]].tolist(), strict=True)))

        start = scores(poses[0])
        last = scores(poses[-1])
        if which == "goal":
            assert all(x["placed"] for x in start.values())
        delta = np.linalg.norm(poses[-1, :, :3] - poses[0, :, :3], axis=-1) * 1000
        drift = np.linalg.norm(poses[-1, :, :3] - poses[-1 - round(1 / DT), :, :3], axis=-1) * 1000
        angle = np.degrees(
            (Rotation.from_quat(poses[-1, :, 3:]) * Rotation.from_quat(poses[0, :, 3:]).inv()).magnitude()
        )
        result = {
            "task": folder.name,
            "layout": which,
            "seconds": seconds,
            "elapsed": elapsed,
            "objects": [
                {
                    "slot": k,
                    "mm": float(delta[i]),
                    "degrees": float(angle[i]),
                    "last_second_mm": float(drift[i]),
                    "placed_before": start[k]["placed"],
                    "placed_after": last[k]["placed"],
                }
                for i, k in enumerate(w.slots)
            ],
        }
        name = folder.name + "_" + which
        np.savez_compressed(out / (name + ".npz"), q=a, dt=DT)
        (out / (name + ".json")).write_text(json.dumps(result, indent=2))
        print(
            name,
            elapsed,
            delta.max(),
            angle.max(),
            drift.max(),
            sum(x["placed"] for x in last.values()),
            "/",
            len(w.slots),
            flush=True,
        )


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("folder", type=Path)
    p.add_argument("output", type=Path)
    p.add_argument("--seconds", type=float, default=5.0)
    a = p.parse_args()
    if a.seconds < 1:
        p.error("The final drift window needs at least one second.")
    a.output.mkdir(parents=True, exist_ok=True)
    check(a.folder, a.output, a.seconds)
