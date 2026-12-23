"""SimpleRUA control ticks with two Newton dynamics steps per tick."""

import json
from types import SimpleNamespace

import mujoco
import numpy as np
from sapien import Pose
from sapien.wrapper.pinocchio_model import PinocchioModel
from simple_rua_envs.panda.physics import Physics
from simple_rua_envs.panda.robot import PHYSICS_HZ

from .dynamics import DT, Dynamics


def pose(row):
    return Pose(row[:3], row[[6, 3, 4, 5]])


class Arm:
    """Only Pinocchio kinematics and the pose type come from the SAPIEN package."""

    def __init__(self, sim):
        self.sim = sim
        w = sim.world
        self.rig = json.loads((w.folder / "rig.json").read_text())
        self.pose = pose(np.asarray(w.meta["bodies"]["panda_link0"]["pose"]))
        self.qlimits = np.array(self.rig["robot"]["joint_limits"])
        self.table = self.rig["table"]
        self.tip = w.links["panda_hand_tcp"]
        self.tcp = SimpleNamespace(index=0)
        self.read()

    def create_pinocchio_model(self):
        model = PinocchioModel((self.sim.world.folder / "planner.urdf").read_text(), [0, 0, -9.81])
        model.set_joint_order(self.rig["joint_order"])
        model.set_link_order([self.rig["tip"]])
        return model

    def read(self):
        state = self.sim.a
        self.qpos = state.joint_q.numpy()[:9]
        self.qvel = state.joint_qd.numpy()[:9]
        self.tcp.entity_pose = pose(state.body_q.numpy()[self.tip])


class Controller(Physics):
    def bind(self, env, gripper):
        if gripper != "linear140" or not np.isclose(2 * DT * PHYSICS_HZ, 1):
            raise ValueError("Expected Linear140, 250 Hz control and 500 Hz dynamics")
        self.arm, self.tcp = env, env.tcp
        self.sim = env.sim
        self.model = m = self.sim.solver.mj_model
        self.data = self.sim.solver.mj_data
        self.wrist = m.body("panda_panda_hand").id
        self.weight = m.body_subtreemass[self.wrist] * m.opt.gravity
        self.fingers = {m.body("panda_" + name).id: name for name in ("panda_leftfinger", "panda_rightfinger")}
        self.target = self.sim.q[:9].copy()
        self.force = 0.

    def targets(self, fingers, position, velocity):
        sl = slice(7, 9) if fingers else slice(7)
        if position is not None:
            self.target[sl] = position
        self.sim.qd[sl] = velocity

    def simulate(self):
        sim = self.sim
        sim.q[:9] = (sim.q[:9] + self.target) * .5
        self.force = 0.
        for i in range(2):
            if i:
                sim.q[:9] = self.target
            sim.step()
            if self.job and self.job["tool"] != "gripper":
                # World-aligned interaction force at the hand's incoming joint.
                mujoco.mj_rnePostConstraint(self.model, self.data)
                load = self.data.cfrc_int[self.wrist, 3:] + self.weight
                self.force = max(self.force, float(np.linalg.norm(load)))
        self.arm.read()

    def wrist_force(self):
        return self.force

    def touching(self):
        names = set()
        wrench = np.empty(6)
        for i, pair in enumerate(self.data.contact.geom):
            for body in self.model.geom_bodyid[pair]:
                if body in self.fingers:
                    mujoco.mj_contactForce(self.model, self.data, i, wrench)
                    if wrench[0] > 0:
                        names.add(self.fingers[body])
        return names

    def snapshot(self):
        q = self.sim.snapshot()
        if not np.isfinite(q).all():
            raise FloatingPointError(f"Non-finite Newton state at tick {self.tick}")
        poses = q[9:].reshape(-1, 7)[:, [0, 1, 2, 6, 3, 4, 5]]
        return dict(tick=self.tick, q=q[:9].tolist(), state=self.measure(), step=self.step,
                    moving=self.job is not None, poses=dict(zip(self.sim.world.slots, poses.tolist(), strict=True)))


def load(folder):
    return Arm(Dynamics(folder))
