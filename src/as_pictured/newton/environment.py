"""Live Newton episode using the standard SimpleRUA supervisor."""

from dataclasses import replace
from functools import partial
import json

import numpy as np
from simple_rua.environment import TaskSpec
from simple_rua_envs.panda.physics import BACKTRACK_TICKS, WRIST_LIMIT_N
from simple_rua_envs.panda.robot import CAMERA_HZ, DEFAULT_GRIPPER, GRIPPERS, PHYSICS_HZ

from ..env import AsPictured
from ..scoring import Scorer
from ..sources.organizeit import OrganizeItSource
from . import checkpoint
from .controller import (ACCELERATION, APPROACH_HEIGHT, APPROACH_SPEED, BRAKING_ACCELERATION,
                         JERK, WRIST_APPROACH_SPEED, load)
from .dynamics import (CONTACT_MIDPOINT, CONTACT_ONSET, DT, FRICTION_MIX, IMPEDANCE_RATIO,
                       NOSLIP_ITERATIONS, NOSLIP_TOLERANCE)
from .rtx import RTX
from .set_b import verify_export, verify_poses
from .world import ARMATURE, FINGER_STIFFNESS, World


class NewtonEpisode(AsPictured):
    controller = checkpoint.RecordingController
    warmup = 40
    load = staticmethod(load)

    def __init__(self, task_id, assets, *, mark=lambda _: None, set_b=False):
        if not hasattr(AsPictured, "render_sample"):
            raise RuntimeError("Newton requires SimpleRUA with Panda controller and renderer hooks")
        mark("task")
        task = OrganizeItSource().task(task_id, set_b=set_b)
        self.directory = folder = assets / task_id
        scene = json.loads((folder / "scene.json").read_text())
        if set_b:
            verify_export(task.directory, scene)
        elif "set_b" in scene:
            raise ValueError("Set B export requires --set-b")
        self.set_b = scene.get("set_b")
        self.trace = self.last_report = self.endpoint = None
        self.camera = None
        try:
            self.setup(task, folder, mark)
        except BaseException:
            self.close()
            raise

    def setup(self, task, folder, mark):
        rig = json.loads((folder / "rig.json").read_text())
        self.gripper = DEFAULT_GRIPPER
        width = GRIPPERS[self.gripper]
        self.scorer = Scorer.from_task(task.directory, max_width=width)
        mark("world")
        self.world = w = World(folder, ground_color=.94)
        self.camera = RTX(w, pbr=True, mark=mark)
        mark("goal_settle")
        goal = self.still("goal")
        mark("start_settle")
        start = self.still("start")
        self.spec = TaskSpec(folder.name, self.instruction, rig["robot"], start, CAMERA_HZ, goal,
                             metadata=dict(simulator="newton", renderer="ViewerRTX", gripper=self.gripper,
                                           max_width=width, physics_hz=PHYSICS_HZ, camera_hz=CAMERA_HZ,
                                           contact_physics=dict(solver="SolverMuJoCo", timestep_s=DT,
                                                                substeps=2, wrist_limit_n=WRIST_LIMIT_N,
                                                                armature_kg_m2=ARMATURE,
                                                                path="cubic_hermite_500hz_v2",
                                                                finger_stiffness_n_m=FINGER_STIFFNESS,
                                                                friction_mix=FRICTION_MIX.name,
                                                                solimp_d0=CONTACT_ONSET,
                                                                solimp_midpoint=CONTACT_MIDPOINT,
                                                                impratio=IMPEDANCE_RATIO,
                                                                noslip_iterations=NOSLIP_ITERATIONS,
                                                                noslip_tolerance=NOSLIP_TOLERANCE,
                                                                tcp_approach_m_s=APPROACH_SPEED,
                                                                tcp_approach_height_m=APPROACH_HEIGHT,
                                                                wrist_approach_m_s=WRIST_APPROACH_SPEED,
                                                                braking_m_s2=BRAKING_ACCELERATION,
                                                                link5_hulls=3,
                                                                joint_accel_rad_s2=ACCELERATION.tolist(),
                                                                joint_jerk_rad_s3=JERK.tolist(),
                                                                backtrack_ticks=BACKTRACK_TICKS),
                                           time_limit_s=self.scorer.limit, joint_names=rig["joint_names"],
                                           pose_trace_version=2, host_timing=2, revalidate_static_frames=True))

    def configure_endpoint(self, path, seconds):
        self.signature = checkpoint.identity(self.directory, self.spec.metadata["contact_physics"])
        if path is None:
            return
        source = checkpoint.read(path, self.signature)
        meta, arrays = source
        self.controller = partial(self.controller, endpoint=source)
        q = arrays["joint_q"]
        n = len(self.world.meta["home"])
        self.world.place(q[:n], dict(zip(self.world.slots, q[n:].reshape(-1, 7), strict=True)))
        for _ in range(self.warmup):
            start = self.camera.rgb()
        self.scorer.limit = seconds
        self.spec.metadata.update(time_limit_s=seconds, continuation=dict(
            source=str(path.resolve()), tick=meta["tick"], total_ticks=meta["total_ticks"],
            seconds=meta["seconds"], step=meta["step"], moving=bool(meta["job"])))
        instruction = f"Continue from the current scene. You have {seconds} additional seconds. "
        if meta["job"]:
            instruction += "A previous motion is still running. Check the arm before commanding it. "
        self.spec = replace(self.spec, start=start, instruction=instruction + self.instruction)

    def evaluate(self, sample, seconds):
        if self.set_b and self.endpoint is None:
            if sample["tick"] != 0:
                raise ValueError("Missing Newton initial sample")
            if "continuation" not in self.spec.metadata:
                poses = {k: np.asarray(v)[[0, 1, 2, 4, 5, 6, 3]] for k, v in sample["poses"].items()}
                verify_poses(poses, self.world.meta["start"], "Set B tick 0")
        result = super().evaluate(sample, seconds)
        meta, arrays = sample.pop("endpoint")
        if meta["job"] and "path" not in arrays:
            previous = self.endpoint[1]
            arrays["path"] = previous["path"]
            if "path_velocity" in previous:
                arrays["path_velocity"] = previous["path_velocity"]
        self.endpoint = meta, arrays
        self.endpoint_seconds = seconds
        return result

    def save_endpoint(self, path):
        checkpoint.save(path, self.signature, self.endpoint, self.endpoint_seconds)

    def still(self, layout):
        w = self.world
        w.place(w.meta["home"], w.meta[layout])
        for _ in range(self.warmup):
            rgb = self.camera.rgb()
        return rgb

    def render_sample(self, row):
        self.world.place(row["q"], {k: np.asarray(p)[[0, 1, 2, 4, 5, 6, 3]] for k, p in row["poses"].items()})
        return self.camera.rgb()

    def close(self):
        try:
            super().close()
        finally:
            if self.camera is not None:
                self.camera.close()
                self.camera = None
