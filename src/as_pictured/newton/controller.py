"""SimpleRUA control ticks with two Newton dynamics steps per tick."""

import json
from types import SimpleNamespace

import mujoco
import numpy as np
from scipy.interpolate import CubicSpline
from sapien import Pose
from sapien.wrapper.pinocchio_model import PinocchioModel
from simple_rua_envs.panda.motion import JOINT_ACCELERATION, JOINT_SPEED, segment_ticks
from simple_rua_envs.panda.physics import Physics
from simple_rua_envs.panda.robot import ARM_DAMPING, PHYSICS_HZ

from .dynamics import DT, Dynamics
from .world import ARMATURE


# Panda limits from libfranka 0.9.2 rate_limiting.h. Keep the benchmark's
# nominal acceleration ceiling and leave headroom for tracking error.
ACCELERATION = np.minimum(JOINT_ACCELERATION, [15., 7.5, 10., 12.5, 15., 20., 20.])
JERK = np.array([7500., 3750., 5000., 6250., 7500., 10000., 10000.])


def substep_velocity(q, ends):
    """Hermite midpoint between each pair of 250 Hz poses, at rest at waypoints."""
    delta = np.diff(q, axis=0)
    tangent = np.zeros_like(q)
    tangent[1:-1] = (delta[1:] + delta[:-1]) * .5
    tangent[ends] = 0
    offset = np.diff(tangent, axis=0) / 8
    return np.stack((delta * .5 - offset, delta * .5 + offset), axis=1).reshape(-1, 7) / DT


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
        # Newton already compensates gravity on every robot link.
        model = PinocchioModel((self.sim.world.folder / "planner.urdf").read_text(), [0, 0, 0])
        model.set_joint_order(self.rig["joint_order"])
        model.set_link_order([self.rig["tip"]])
        return model

    def read(self):
        state = self.sim.a
        self.qpos = state.joint_q.numpy()[:9]
        self.qvel = state.joint_qd.numpy()[:9]
        self.tcp.entity_pose = pose(state.body_q.numpy()[self.tip])


class Controller(Physics):
    def sample_segment(self, knots):
        """Keep waypoint stops, smooth IK knots and bound the sampled joint accelerations."""
        curve = CubicSpline(np.linspace(0, 1, len(knots)), knots, bc_type="natural")
        n = segment_ticks(knots)
        while n < 89 * PHYSICS_HZ:
            t = np.arange(n + 1) / n
            # Ease acceleration into and out of each stop over four control ticks.
            u = np.convolve(np.pad(t*t*(3-2*t), 4, mode="edge"), np.full(5, .2), mode="valid")
            q = curve(u)
            q[-1] = knots[-1]
            v = substep_velocity(q, [-1])
            a = np.diff(v, axis=0, prepend=0., append=0.) / DT
            jerk = np.diff(a, axis=0, prepend=0., append=0.) / DT
            scale = max(np.max(abs(v) / (.99 * JOINT_SPEED)),
                        np.sqrt(np.max(abs(a) / (.95 * ACCELERATION))),
                        np.cbrt(np.max(abs(jerk) / JERK)))
            if scale <= 1.:
                midpoint = q[:-1] + v[::2] * DT
                samples = np.vstack((midpoint, q[1:]))
                lower, upper = self.planner.limits.T
                if np.any(samples < lower) or np.any(samples > upper):
                    raise ValueError("Interpolated path exceeds joint limits. No motion submitted.")
                return q[1:]
            n = max(n + 1, int(np.ceil(n * scale)))
        raise ValueError("Joint acceleration limits require a slower path than the tool timeout allows.")

    def arm_velocity_targets(self, path, ends, current):
        # implicitfast evaluates drive damping at the updated velocity but
        # position error at the start of each 2 ms step. Compensate that lead.
        q = current.copy()
        positions = np.vstack((q[:7], path))
        v = substep_velocity(positions, ends)
        a = np.diff(v, axis=0, prepend=0.) / DT
        lead = v * DT
        lead[::2] = .5 * np.diff(positions, axis=0)
        tau = a * self.armature + v * self.model.dof_damping[:7] - lead * self.model.actuator_gainprm[:14:2, 0]
        dq, ddq = np.zeros(9), np.zeros(9)
        model = self.planner.model
        for i in range(len(v)):
            q[:7] = positions[i // 2]
            if i % 2:
                q[:7] += DT * v[i - 1]
            dq[:7], ddq[:7] = v[i], a[i]
            tau[i] += model.compute_inverse_dynamics(q, dq, ddq)[:7]
        return (v + tau / ARM_DAMPING).reshape(-1, 2, 7)

    def retreat_targets(self, knots):
        path = self.sample_segment(knots)
        return path, self.arm_velocity_targets(path, [len(path)], self.arm.qpos)

    def bind(self, env, gripper):
        if gripper != "linear140" or not np.isclose(2 * DT * PHYSICS_HZ, 1):
            raise ValueError("Expected Linear140, 250 Hz control and 500 Hz dynamics")
        self.arm, self.tcp = env, env.tcp
        self.sim = env.sim
        self.model = m = self.sim.solver.mj_model
        self.armature = m.dof_armature[:7]
        if not np.allclose(self.armature, ARMATURE) or np.any(m.dof_armature[7:9]):
            raise ValueError("Expected Panda rotor inertia on seven arm joints only")
        if not np.allclose(m.actuator_gainprm[1:14:2, 0], ARM_DAMPING):
            raise ValueError("Unexpected Panda velocity drive gains")
        self.data = self.sim.solver.mj_data
        self.wrist = m.body("panda_panda_hand").id
        self.weight = m.body_subtreemass[self.wrist] * m.opt.gravity
        self.fingers = {m.body("panda_" + name).id: name for name in ("panda_leftfinger", "panda_rightfinger")}
        self.target = self.sim.q[:9].copy()
        self.force = 0.
        self.second_velocity = None

    def targets(self, fingers, position, velocity):
        sl = slice(7, 9) if fingers else slice(7)
        if position is not None:
            self.target[sl] = position
        if velocity.ndim == 2:
            velocity, self.second_velocity = velocity
        self.sim.qd[sl] = velocity

    def simulate(self):
        sim = self.sim
        sim.q[:9] = (sim.q[:9] + self.target) * .5
        self.force = 0.
        for i in range(2):
            if i:
                sim.q[:9] = self.target
                if self.second_velocity is not None:
                    sim.qd[:7] = self.second_velocity
                    self.second_velocity = None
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
