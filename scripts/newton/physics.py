"""Independent Newton dynamics probes. No recorded object poses are applied after reset."""

import argparse
import json
import time
from pathlib import Path

import newton as nt
import numpy as np
from scipy.spatial.transform import Rotation
from world import World

from as_pictured.scoring import Scorer
from as_pictured.sources.organizeit import OrganizeItSource

DT = 0.002


class Dynamics:
    def __init__(self, folder):
        self.world = w = World(folder, False, "cpu")
        self.control = w.model.control()
        self.a = w.state
        self.b = w.model.state()
        self.solver = nt.solvers.SolverMuJoCo(
            w.model,
            use_mujoco_cpu=True,
            enable_multiccd=True,
            iterations=30,
            cone="elliptic",
            impratio=100,
            integrator="implicitfast",
        )
        m = self.solver.mj_model
        assert m.body_gravcomp.sum() > 0
        m.geom_solref[:] = [0.005, 1.0]
        # Newton passes a 10 cm proximity band to MuJoCo. Only physical contacts are needed.
        m.geom_gap[:] = 0.0
        m.geom_condim[:] = 6
        m.geom_friction[:, 1:] = [0.003, 0.001]
        self.q = self.control.joint_target_q.numpy()
        self.qd = self.control.joint_target_qd.numpy()

    def step(self):
        self.solver.step(self.a, self.b, self.control, None, DT)
        self.a, self.b = self.b, self.a

    def snapshot(self):
        return self.a.joint_q.numpy().copy()


def check(folder, out, seconds):
    scorer = Scorer.from_task(OrganizeItSource().task(folder.name).directory)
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
