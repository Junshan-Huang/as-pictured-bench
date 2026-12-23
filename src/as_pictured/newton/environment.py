"""Live Newton + ViewerRTX episode using the standard SimpleRUA supervisor."""

import json

import numpy as np
from simple_rua.environment import TaskSpec
from simple_rua_envs.panda.physics import BACKTRACK_TICKS, WRIST_LIMIT_N
from simple_rua_envs.panda.robot import CAMERA_HZ, DEFAULT_GRIPPER, GRIPPERS, PHYSICS_HZ

from ..env import AsPictured
from ..scoring import Scorer
from ..sources.organizeit import OrganizeItSource
from .controller import (ACCELERATION, APPROACH_HEIGHT, APPROACH_SPEED, BRAKING_ACCELERATION,
                         JERK, WRIST_APPROACH_SPEED, Controller, load)
from .dynamics import (CONTACT_MIDPOINT, CONTACT_ONSET, DT, FRICTION_MIX, IMPEDANCE_RATIO,
                       NOSLIP_ITERATIONS, NOSLIP_TOLERANCE)
from .rtx import RTX
from .world import ARMATURE, FINGER_STIFFNESS, World


class NewtonEpisode(AsPictured):
    controller = Controller
    load = staticmethod(load)

    def __init__(self, task_id, assets, *, mark=lambda _: None):
        if not hasattr(AsPictured, "render_sample"):
            raise RuntimeError("Newton requires SimpleRUA with Panda controller and renderer hooks")
        mark("task")
        task = OrganizeItSource().task(task_id)
        self.directory = folder = assets / task_id
        rig = json.loads((folder / "rig.json").read_text())
        self.gripper = DEFAULT_GRIPPER
        width = GRIPPERS[self.gripper]
        self.scorer = Scorer.from_task(task.directory, max_width=width)
        self.trace = self.last_report = None
        mark("world")
        self.world = w = World(folder, ground_color=.94)
        self.camera = RTX(w, pbr=True, mark=mark)
        try:
            mark("goal_settle")
            goal = self.still("goal")
            mark("start_settle")
            start = self.still("start")
            self.spec = TaskSpec(task_id, self.instruction, rig["robot"], start, CAMERA_HZ, goal,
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
        except BaseException:
            self.close()
            raise

    def still(self, layout):
        w = self.world
        w.place(w.meta["home"], w.meta[layout])
        for _ in range(40):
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
