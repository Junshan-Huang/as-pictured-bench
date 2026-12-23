"""Private physics state at the most recently evaluated Newton camera sample."""

from hashlib import sha256
import json
import os

import mujoco
import newton
import numpy as np
import warp

from .controller import Controller
from .dynamics import DT

INTEGRATION = mujoco.mjtState.mjSTATE_INTEGRATION


def identity(folder, physics):
    """Bind a checkpoint to the actual export, including collision arrays and slot order."""
    digest = sha256()
    for path in sorted(folder.iterdir()):
        if path.suffix in {".npz", ".urdf", ".png"} or path.name in {"scene.json", "rig.json"}:
            digest.update(path.name.encode() + b"\0")
            with path.open("rb") as f:
                for chunk in iter(lambda: f.read(1 << 20), b""):
                    digest.update(chunk)
    return dict(version=1, task=folder.name, export_sha256=digest.hexdigest(), dt=DT,
                newton=newton.__version__, mujoco=mujoco.__version__, warp=warp.__version__,
                physics=json.loads(json.dumps(physics)))


def save(path, signature, sample, seconds):
    meta, arrays = sample
    header = json.dumps(dict(identity=signature, seconds=seconds, **meta), allow_nan=False)
    temp = path.with_suffix(".tmp")
    with temp.open("xb") as f:
        np.savez_compressed(f, header=header, **arrays)
        f.flush()
        os.fsync(f.fileno())
    temp.replace(path)


def read(path, signature):
    with np.load(path, allow_pickle=False) as data:
        meta = json.loads(data["header"].item())
        if meta.pop("identity") != signature:
            raise ValueError("Newton endpoint does not match this task, export, engine or physics")
        arrays = {name: data[name] for name in data.files if name != "header"}
    if not all(np.isfinite(x).all() for x in arrays.values()):
        raise ValueError("Non-finite Newton endpoint")
    return meta, arrays


class RecordEndpoint:
    """Send the exact scored state over the existing private physics pipe."""

    def __init__(self, *args, endpoint=None):
        super().__init__(*args)
        self.prior_ticks = 0
        self.sent_path = None
        self.initial_contacts = None
        if endpoint is not None:
            self.restore(*endpoint)

    def snapshot(self):
        row = super().snapshot()
        mj = np.empty(mujoco.mj_stateSize(self.model, INTEGRATION))
        mujoco.mj_getState(self.model, self.data, mj, INTEGRATION)
        ticks = self.prior_ticks + self.tick
        arrays = dict(integration=mj, drive=self.sim.q.copy(), velocity=self.sim.qd.copy(),
                      target=self.target.copy())
        for name in ("joint_q", "joint_qd", "body_q", "body_qd"):
            arrays[name] = getattr(self.sim.a, name).numpy().copy()
        job = None
        if self.job:
            job = {k: v for k, v in self.job.items() if k not in ("path", "velocity")}
            job["start"] -= self.tick
            # A path can span thousands of ticks. Transfer it once per motion or retreat.
            if self.job["path"] is not self.sent_path:
                self.sent_path = self.job["path"]
                arrays["path"] = self.sent_path
                if "velocity" in self.job:
                    arrays["path_velocity"] = self.job["velocity"]
        state = row["state"]
        meta = dict(tick=self.tick, total_ticks=ticks, step=self.step, job=job,
                    contacts=[state["left_contact"], state["right_contact"]])
        row["endpoint"] = meta, arrays
        return row

    def restore(self, meta, arrays):
        mujoco.mj_setState(self.model, self.data, arrays["integration"], INTEGRATION)
        for name in ("joint_q", "joint_qd", "body_q", "body_qd"):
            getattr(self.sim.a, name).assign(arrays[name])
        self.sim.q[:] = arrays["drive"]
        self.sim.qd[:] = arrays["velocity"]
        self.target[:] = arrays["target"]
        self.prior_ticks = meta["total_ticks"]
        self.initial_contacts = {name for name, on in zip(dict.fromkeys(self.fingers.values()), meta["contacts"], strict=True) if on}
        if meta["job"]:
            self.job = dict(meta["job"], path=arrays["path"])
            if "path_velocity" in arrays:
                self.job["velocity"] = arrays["path_velocity"]
            self.mark("motion.begin", step=self.step, tool=self.job["tool"], resumed=True)

    def touching(self):
        # Contact forces are derived data from the previous substep, absent in mj_setState.
        if self.initial_contacts is not None and self.tick == 0:
            return self.initial_contacts
        return super().touching()

    def mark(self, event, **data):
        if event == "motion.backtrack" and self.prior_ticks:
            data["source_tick"] = max(-self.prior_ticks, self.tick - len(self.history))
        # The old command has no tool call in the new agent session.
        if self.step == 0 and event.startswith("motion."):
            event = "continuation." + event
        return super().mark(event, **data)


class RecordingController(RecordEndpoint, Controller):
    def snapshot(self):
        row = super().snapshot()
        meta, arrays = row["endpoint"]
        n = min(meta["total_ticks"], len(self.history))
        indices = np.arange(self.tick-n, self.tick) % len(self.history)
        arrays["history"] = self.history[indices]
        meta.update(previous_force=self.previous_force, force=self.force)
        return row

    def restore(self, meta, arrays):
        super().restore(meta, arrays)
        self.arm.read()
        self.force, self.previous_force = meta["force"], meta["previous_force"]
        n = min(self.prior_ticks, len(self.history))
        if n:
            self.history[-n:] = arrays["history"]

    def retreat_targets(self, knots):
        # The segment clock starts at zero. Include pre-cut samples for an early stall.
        extra = min(self.prior_ticks, len(self.history) - self.tick)
        if extra > 0:
            knots = np.vstack((knots, self.history[-extra:][::-1]))
        return super().retreat_targets(knots)
