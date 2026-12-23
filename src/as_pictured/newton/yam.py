"""Dual I2RT YAM in Newton. Mount the calibrated RoboCurve rig in tabletop coordinates."""

from hashlib import sha256
import json
import time

import mujoco
import newton as nt
import numpy as np
import warp as wp
from scipy.spatial.transform import Rotation
from simple_rua.environment import MotionResult, TaskSpec
from simple_rua_envs import yam
from simple_rua_envs.panda.physics import Physics
from simple_rua_envs.panda.robot import CAMERA_HZ, PHYSICS_HZ
from simple_rua_envs.yam import FORWARD, HOME, OPEN, SIDES
from yam_arena import YAM_URDF, constants as c, station
from yam_arena.analysis import read_stl

from ..scoring import Scorer
from .checkpoint import RecordEndpoint
from .dynamics import DT, Dynamics
from .environment import NewtonEpisode
from .yam_camera import YamCamera
from .world import World, xf


def robot_digest():
    """The robot and hulls come from outside the hashed OrganizeIt export."""
    digest = sha256(YAM_URDF.read_bytes())
    for path in sorted((YAM_URDF.parent / "collision").rglob("*.stl")):
        digest.update(path.relative_to(YAM_URDF.parent).as_posix().encode() + b"\0")
        digest.update(path.read_bytes())
    return digest.hexdigest()


def covers(b, links):
    """Station link2/3 covers replace the plain visual meshes. Leave the URDF hulls intact."""
    cfg = b.ShapeConfig(density=0, has_shape_collision=False, has_particle_collision=False)
    for link, parts in station.ARM_PARTS.items():
        ids = [links[side + "/" + link] for side in SIDES]
        for i, body in enumerate(b.shape_body):
            if body in ids:
                b.shape_flags[i] &= ~nt.ShapeFlags.VISIBLE
        for color, path in parts.items():
            vertices = read_stl(path).reshape(-1, 3) @ station.ARM_PART_ROT.T + station.ARM_PART_POS[link]
            rgb = station.ARM_WHITE if color == "white" else station.ARM_BLACK
            mesh = nt.Mesh(vertices, np.arange(len(vertices)), color=rgb, compute_inertia=False)
            for body in ids:
                b.add_shape_mesh(body, mesh=mesh, color=rgb, cfg=cfg)


class YamWorld(World):
    def add_robot(self, b, bodies, render):
        self.table = json.loads((self.folder / "rig.json").read_text())["table"]
        # Align the station tabletop with the export. Keep 5 cm from mount axis to near edge.
        self.shift = np.array([0., .05 - self.table["width"] / 2, self.table["height"] - station.TABLE_TOP])
        self.bases = {s: self.shift + FORWARD.apply(station.BASES[s]) for s in SIDES}
        self.links = {}
        for name in list(bodies):
            if name.startswith("panda_") or name in ("pedestal", "camera_link"):
                del bodies[name]
        for side, pos in self.bases.items():
            first = len(b.body_label)
            b.add_urdf(str(YAM_URDF), xform=xf(np.r_[pos, FORWARD.as_quat()]), floating=False,
                       enable_self_collisions=False)
            for i in range(first, len(b.body_label)):
                self.links[side + "/" + b.body_label[i].split("/")[-1]] = i
            for labels in (b.articulation_label, b.body_label, b.joint_label, b.shape_label):
                for i, label in enumerate(labels):
                    if label.startswith("yam"):
                        labels[i] = side + "_" + label
        if render:
            covers(b, self.links)
        if [name.split("/")[-1] for name in b.joint_label] != (["fixed_base"] + c.ALL_JOINTS) * 2:
            raise ValueError("Unexpected YAM joint ordering")
        # Robot-only collision exclusions are local to each URDF. The arms can hit one another.
        b.custom_attributes["mujoco:gravcomp"].values.update(dict.fromkeys(self.links.values(), 1.))
        self.meta["home"] = HOME
        b.joint_q[:] = b.joint_target_q[:] = HOME
        drives = ([c.SHOULDER] * 3 + [c.WRIST] * 3 + [c.GRIPPER] * 2) * 2
        b.joint_target_ke[:] = [d["stiffness"] for d in drives]
        b.joint_target_kd[:] = [d["damping"] for d in drives]
        b.joint_effort_limit[:] = [d["effort"] for d in drives]
        b.joint_velocity_limit[:] = [d["velocity"] for d in drives]
        b.joint_friction[:] = [d.get("friction", 0.) for d in drives]
        b.joint_target_mode[:] = [int(nt.JointTargetMode.POSITION)] * len(HOME)


def load(folder):
    with wp.ScopedDevice("cpu"):
        return Dynamics(folder, world=YamWorld)


class YamMotion(Physics):
    """One clock, one synchronized pair of targets and a shared contact solver."""

    def __init__(self, sim, gripper, output, published, stop):
        self.sim, self.gripper = sim, gripper
        self.model = m = sim.solver.mj_model
        self.data = sim.solver.mj_data
        self.fingers = {m.body(f"{side}_yam_tip_{tip}").id: side for side in SIDES for tip in SIDES}
        self.origin = np.array([0., 0., sim.world.table["height"]])
        self.target = sim.q[:16].copy()
        self.init_clock(output, published, stop)

    def solve_ik(self, x, y, z, yaw=None, quat_wxyz=None, arm=None):
        if arm not in SIDES:
            raise ValueError("Select arm='left' or 'right'")
        q = yam.solve(self.sim.world.bases[arm] - self.origin, x, y, z, yaw, quat_wxyz)
        return dict(arm=arm, joints=q)

    def validate_actions(self, actions):
        with self.lock:
            start = self.target.copy()
        ticks = 0
        for action in actions:
            if action["tool"] != "move_j":
                raise ValueError("YAM expects synchronized move_j targets")
            path, _ = yam.path(start, action["points"], PHYSICS_HZ)
            start = path[-1]
            ticks += len(path) + PHYSICS_HZ // 2
        if ticks > PHYSICS_HZ * 85:
            raise ValueError("Sequence exceeds the tool timeout. Split the actions.")

    def submit(self, tool, args):
        if tool != "move_j":
            raise ValueError("YAM expects synchronized move_j targets")
        with self.lock:
            if self.job is not None or self.stop.is_set():
                raise RuntimeError("YAM is busy or stopped")
            begin = time.monotonic_ns()
            path, ends = yam.path(self.target, args["points"], PHYSICS_HZ)
            self.step += 1
            self.job = dict(start=self.tick, path=path, ends=ends, index=0, tool=tool)
            self.mark("motion.begin", step=self.step, tool=tool, points=args["points"], end_offsets=ends,
                      plan_start_ns=begin, plan_end_ns=time.monotonic_ns())
            return self.job

    def advance(self):
        job = self.job
        if job:
            elapsed = self.tick + 1 - job["start"]
            self.target[:] = job["path"][min(elapsed, len(job["path"])) - 1]
        self.sim.q[:16] = .5 * (self.sim.q[:16] + self.target)
        self.sim.step()
        self.sim.q[:16] = self.target
        self.sim.step()
        self.tick += 1
        if not job or elapsed < job["ends"][job["index"]]:
            return
        index = job["index"] + 1
        final = index == len(job["ends"])
        if final and elapsed < len(job["path"]) + PHYSICS_HZ // 2:
            return
        error = abs(self.sim.snapshot()[:16] - self.target).reshape(2, 8)[:, :6].max()
        motion = "stalled" if final and error > .06 else "completed"
        measured = self.measure()
        self.mark("motion.waypoint", step=self.step, index=index, measured=measured, motion=motion)
        if not final:
            job["index"] = index
            return
        if motion == "stalled":
            self.target[:] = self.sim.snapshot()[:16]
        job["result"] = MotionResult(self.step, self.tick, motion, index)
        self.mark("motion.end", step=self.step, motion=motion, measured=measured)
        self.job = None
        self.lock.notify_all()

    def touching(self):
        touched = set()
        wrench = np.empty(6)
        for i, pair in enumerate(self.data.contact.geom):
            for body in self.model.geom_bodyid[pair]:
                if body in self.fingers:
                    mujoco.mj_contactForce(self.model, self.data, i, wrench)
                    if wrench[0] > 0:
                        touched.add(self.fingers[body])
        return touched

    def measure(self):
        q = self.sim.a.joint_q.numpy()[:16]
        state = dict(joint_pos=yam.joint_pos(q))
        hands = self.sim.a.body_q.numpy()
        for side in SIDES:
            pose = hands[self.sim.world.links[side + "/gripper"]]
            r = Rotation.from_quat(pose[3:])
            xyz = pose[:3] + r.apply(c.TCP_OFFSET) - self.origin
            state[side] = dict(xyz=xyz.round(6).tolist(), quat_wxyz=r.as_quat(scalar_first=True).round(7).tolist())
        return state

    def snapshot(self):
        q = self.sim.snapshot()
        if not np.isfinite(q).all():
            raise FloatingPointError(f"Non-finite YAM state at tick {self.tick}")
        state = self.measure()
        contacts = self.touching()
        state.update(width=min(state["joint_pos"][6::7]) * OPEN,
                     left_contact="left" in contacts, right_contact="right" in contacts)
        poses = q[16:].reshape(-1, 7)[:, [0, 1, 2, 6, 3, 4, 5]]
        return dict(tick=self.tick, q=q[:16].tolist(), step=self.step, state=state, moving=self.job is not None,
                    poses=dict(zip(self.sim.world.slots, poses.tolist(), strict=True)))


class YamController(RecordEndpoint, YamMotion):
    pass


class YamEpisode(NewtonEpisode):
    controller = YamController
    load = staticmethod(load)
    warmup = 1
    instruction = ("Rearrange the tabletop to match the goal, including orientations. Time runs while you think. "
                   "Use the overhead view above the left and right wrist views. Release all objects, open both "
                   "grippers fully and keep the arms still for at least one second before exiting.")

    def setup(self, task, folder, mark):
        self.gripper = "yam"
        self.scorer = Scorer.from_task(task.directory, max_width=OPEN)
        mark("world")
        self.world = w = YamWorld(folder)
        mark("cameras")
        self.camera = YamCamera(w)
        goal = self.still("goal")
        start = self.still("start")
        bases = {s: (v - [0, 0, w.table["height"]]).tolist() for s, v in w.bases.items()}
        robot = dict(robot="Dual I2RT YAM",
                     description="Table centre in metres, x right, y forward, z up. Both bases face +y. "
                     "move_j and joint_pos use [left q1..6, left opening, right q1..6, right opening]. "
                     "Angles in radians, opening 0 closed to 1 fully open. Both arms move together. "
                     "solve_ik requires arm left or right and returns six joints for that arm. "
                     "Yaw in degrees about +z, zero closes along table x with TCP pointing down. "
                     "No automatic collision avoidance. For the top 1280x720 image use "
                     "from camera import project_xyz, pixel_to_xy. "
                     "Below it are two 640x360 wrist views, left then right.",
                     table=dict(center_m=[0, 0, 0], size_xy_m=[w.table["length"], w.table["width"]]),
                     bases=bases, joint_limits=yam.LIMITS.tolist(), max_gap_m=OPEN,
                     tcp_offset_m=c.TCP_OFFSET, pad_tip_past_tcp_m=c.PAD_TIP_PAST_TCP,
                     camera=self.camera.calibration())
        physics = dict(solver="SolverMuJoCo", timestep_s=DT, substeps=2, robot="yam",
                       station=station.rig().name, robot_sha256=robot_digest(), bases=bases, shoulder=c.SHOULDER,
                       wrist=c.WRIST, gripper=c.GRIPPER, path="synchronized_joint_smoothstep")
        self.spec = TaskSpec(folder.name, self.instruction, robot, start, CAMERA_HZ, goal,
                             tools=("move_j", "solve_ik"),
                             metadata=dict(simulator="newton", renderer="SensorCamera", gripper="yam",
                                           max_width=OPEN, physics_hz=PHYSICS_HZ, camera_hz=CAMERA_HZ,
                                           contact_physics=physics, time_limit_s=self.scorer.limit,
                                           joint_names=[s + "/" + j for s in SIDES for j in c.ALL_JOINTS],
                                           pose_trace_version=3, host_timing=2, revalidate_static_frames=True))

    @staticmethod
    def moved(key, previous):
        delta = abs(key - previous)
        arms = delta[:16].reshape(2, 8)
        return (arms[:, :6].sum() >= .00015 or arms[:, 6:].max() >= .00005
                or np.any(delta[16:] >= .0001))

    @staticmethod
    def public_state(state):
        return {k: state[k] for k in ("joint_pos", "left", "right")}

    @staticmethod
    def trace_state(sample):
        return dict(sample["state"], q=sample["q"])


async def probe(call, update):
    update("Check dual YAM joint motion, grippers and the three camera views.")
    await call("observe_goal")
    ready = yam.joint_pos(HOME)
    left, right = ready.copy(), ready.copy()
    left[0], left[6] = .25, .4
    right[7], right[13] = -.25, .4
    for point in (left, right, ready):
        reply = await call("move_j", points=[point])
        result = json.loads(reply.content[0].text)
        if "error" in result:
            raise RuntimeError(result["error"])
    await call("observe")
