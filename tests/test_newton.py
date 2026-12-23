"""Run with ASP_NEWTON_ASSETS set to the freshly exported Set B root."""

import os
from pathlib import Path
import threading
from types import SimpleNamespace
import unittest

import numpy as np


@unittest.skipUnless(os.getenv("ASP_NEWTON_ASSETS"), "needs exported Newton assets")
class TestNewton(unittest.TestCase):
    def setUp(self):
        from as_pictured.newton.controller import Controller, load

        self.events = []
        self.control = Controller(load(Path(os.environ["ASP_NEWTON_ASSETS"]) / "oi_0930"), "linear140",
                                  SimpleNamespace(send=self.events.append), None, threading.Event())

    def move(self, tool, **kwargs):
        p = self.control
        job = p.submit(tool, kwargs)
        heights = []
        with p.lock:
            for _ in range(len(job["path"]) + 500):
                p.advance()
                heights.append(p.tcp.entity_pose.p[2] - p.origin[2])
                if p.job is None:
                    return job["result"], min(heights)
        self.fail("Motion exceeded its path and retreat budget")

    def test_kinematics_and_wrist(self):
        p = self.control
        with p.lock:
            for _ in range(250):
                p.advance()
        before = p.snapshot()
        self.assertEqual(len(before["poses"]), 7)
        target = [.4735, .277, .25]
        joints = p.solve_ik(*target, yaw=-51)["joints"]
        p.validate_actions([dict(tool="move_j", points=[joints])])
        self.assertEqual(before, p.snapshot())
        result, _ = self.move("move_j", points=[joints])
        self.assertEqual(result.motion, "completed")
        np.testing.assert_allclose(p.measure()["xyz"], target, atol=.001)
        quat = p.measure()["quat_wxyz"]
        result, _ = self.move("move_l", points=[[*target[:2], .2, *quat]])
        self.assertEqual(result.motion, "completed")
        self.move("gripper", width=.085)
        result, lowest = self.move("move_xyzyaw", points=[[.4735, .277, .16, -51], [.4735, .277, .03, -51]])
        self.assertEqual((result.motion, result.waypoint), ("stalled", 2))
        retreat, = [e for e in self.events if e.kind == "motion.backtrack"]
        self.assertGreaterEqual(retreat.data["force_n"], 50.)
        self.assertEqual(retreat.tick - retreat.data["source_tick"], 25)
        crossing, = [e for e in self.events if e.kind == "motion.wrist_limit"]
        self.assertEqual(crossing.tick + 1, retreat.tick)
        self.assertIn(crossing.data["substep"], (1, 2))
        self.assertLess(crossing.data["previous_substep_n"], 50.)
        self.assertGreaterEqual(crossing.data["force_n"], 50.)
        self.assertLess(retreat.data["force_n"], 80.)
        # Travel over 100 ms depends on approach speed. Verify the measured
        # return pose and clearance instead of assuming a fixed flight height.
        np.testing.assert_allclose(p.arm.qpos[:7], retreat.data["target"], atol=.001)
        self.assertGreater(p.measure()["xyz"][2], lowest + .005)
        self.assertFalse(p.touching())

    def test_off_center_pen_lift_and_release(self):
        from scipy.spatial.transform import Rotation

        p = self.control
        w = p.sim.world
        q = np.array([.24693385, -.43587145, .11100859, -2.59086609, .05615988,
                      2.15662217, 1.10196376, .0250057, .0250057])
        w.place(q, w.meta["start"])
        p.target[:] = p.sim.q[:9] = q
        p.arm.read()
        for _ in range(25):
            p.advance()

        def pen():
            state = p.sim.a.body_q.numpy()
            tcp, obj = state[p.arm.tip], state[w.ids["pen-1-1"]]
            orientation = Rotation.from_quat(tcp[3:]).inv() * Rotation.from_quat(obj[3:])
            return obj[2], orientation.apply([0, 1, 0])

        self.move("move_xyzyaw", points=[[.181, -.117, .1, -66.3], [.181, -.117, .013, -66.3]])
        self.move("gripper", width=0.)
        z, axis = pen()
        self.assertEqual(len(p.touching()), 2)
        result, _ = self.move("move_xyzyaw", points=[[.181, -.117, .1, -66.3], [.24, 0., .3, -66.3]])
        self.assertEqual(result.motion, "completed")
        for _ in range(500):
            p.advance()
        lifted, now = pen()
        self.assertGreater(lifted - z, .25)
        self.assertGreater(now @ axis, np.cos(np.deg2rad(5)))
        self.move("gripper", width=.05)
        self.assertFalse(p.touching())
        self.assertLess(pen()[0], lifted - .15)

    def test_holder_braking_slip(self):
        p = self.control
        for _ in range(100):
            p.advance()
        self.move("move_xyzyaw", points=[[.4725, .279, .22, 90], [.4725, .279, .088, 90]])
        self.move("gripper", width=.076)
        self.move("move_xyzyaw", points=[[.4725, .279, .12, 90]])
        for _ in range(600):
            p.advance()
        result, _ = self.move("move_xyzyaw", points=[[.493, .132, .12, 90], [.493, .132, .0885, 90]])
        self.assertEqual(result.motion, "completed")
        self.move("gripper", width=.14)
        xy = p.snapshot()["poses"]["pen_holder-1-1"][:2]
        self.assertLess(np.linalg.norm(np.subtract(xy, [.4914, .1281])), .005)

    def test_phone_approach_without_wrist_impulse(self):
        # oi_0930, Opus 5.6 motion 50. The old J7 drive saturated in both
        # directions and tripped the wrist in free space 70 mm above the table.
        from as_pictured.newton.controller import ACCELERATION, JERK, substep_velocity
        from as_pictured.newton.dynamics import DT
        from simple_rua_envs.panda.motion import JOINT_SPEED

        p = self.control
        w = p.sim.world
        q = np.array([-.3662999, .52398884, .15157723, -1.81550848, -.1045175,
                      2.33177996, -2.45595765, .05499998, .05500002])
        w.place(q, {k: np.r_[-2.-i, 1., .1, v[3:]] for i, (k, v) in enumerate(w.meta["start"].items())})
        p.target[:] = p.sim.q[:9] = q
        p.arm.read()
        np.testing.assert_allclose(p.model.dof_armature[:9], [.1]*7 + [0., 0.])
        np.testing.assert_allclose(p.model.jnt_actfrcrange[:9, 1], [87.]*4 + [12.]*3 + [10.]*2)
        points = [[-.1, .05, .12, 78.], [-.0656, .1863, .09, 74.4], [-.0656, .1863, .0125, 74.4]]
        velocities, forces, positions = [], [], []
        step = p.sim.step

        def observe():
            step()
            velocities.append(p.sim.a.joint_qd.numpy()[:7].copy())
            positions.append(p.sim.a.body_q.numpy()[p.arm.tip, :3].copy() - p.origin)

        with p.lock:
            for _ in range(25):
                p.advance()
            p.sim.step = observe
            job = p.submit("move_xyzyaw", dict(points=points))
            path = np.vstack((p.arm.qpos[:7], job["path"]))
            reference = substep_velocity(path, job["ends"])
            for _ in range(len(path) + 250):
                p.advance()
                forces.append(p.force)
                if p.job is None:
                    break
        self.assertEqual(job["result"].motion, "completed")
        self.assertLess(max(forces), 15.)
        self.assertFalse(any(e.kind == "motion.backtrack" for e in self.events))
        for v in (reference, np.asarray(velocities)):
            a = np.diff(v, axis=0, prepend=0.) / DT
            jerk = np.diff(a, axis=0, prepend=0.) / DT
            self.assertTrue(np.all(abs(v) <= JOINT_SPEED))
            self.assertTrue(np.all(abs(a) <= ACCELERATION))
            self.assertTrue(np.all(abs(jerk) <= JERK))
        xyz = np.asarray(positions)
        np.testing.assert_allclose(xyz[2*np.array(job["ends"])-1], np.array(points)[:, :3], atol=.0002)
        descent = xyz[2*job["ends"][1]:]
        self.assertLess(np.max(abs(descent[:, :2] - points[-1][:2])), .0002)
        self.assertLess(np.diff(descent[:, 2]).max(), .00001)

    def test_recorded_low_descent(self):
        # Same empty work area and command as the 13 mm regression in SimpleRUA.
        p = self.control
        w = p.sim.world
        q = np.array([.69327, -.6571693, -.335866, -2.7322862, -.2329315, 2.0902064, -.2457326, .06996, .06996])
        poses = {k: np.r_[-2.-i, 1., .1, v[3:]] for i, (k, v) in enumerate(w.meta["start"].items())}
        w.place(q, poses)
        p.target[:] = p.sim.q[:9] = q
        p.arm.read()
        points = [[.2466, -.1654, z, 53.2] for z in (.30, .08, .013)]
        result, lowest = self.move("move_xyzyaw", points=points)
        self.assertEqual(result.motion, "completed")
        self.assertGreater(lowest, .0125)
        for _ in range(50):
            p.advance()
        np.testing.assert_allclose(p.measure()["xyz"], points[-1][:3], atol=.001)


@unittest.skipUnless(os.getenv("ASP_NEWTON_BOARDS"), "needs both exported board scenes")
class TestBoard(unittest.TestCase):
    def test_stacked_objects_at_rest(self):
        from as_pictured.newton.dynamics import DT, Dynamics
        from scipy.spatial.transform import Rotation

        for task in ("oi_0326", "oi_0271"):
            with self.subTest(task=task):
                sim = Dynamics(Path(os.environ["ASP_NEWTON_BOARDS"]) / task)
                w = sim.world
                w.place(w.meta["home"], w.meta["goal"])
                if task == "oi_0271":
                    self.assertEqual(len(w.meta["bodies"]["knife-1-1"]["collision"]), 6)
                for _ in range(round(5 / DT)):
                    sim.step()
                first = sim.snapshot()[9:].reshape(-1, 7)
                for _ in range(round(10 / DT)):
                    sim.step()
                last = sim.snapshot()[9:].reshape(-1, 7)
                drift = np.linalg.norm(last[:, :3] - first[:, :3], axis=1)
                turn = Rotation.from_quat(last[:, 3:]) * Rotation.from_quat(first[:, 3:]).inv()
                self.assertLess(drift.max(), 1e-5, w.slots[drift.argmax()])
                self.assertLess(np.rad2deg(turn.magnitude()).max(), .01)

    def test_side_push(self):
        # oi_0271, move 77. Both fingers touch the vertical edge of the
        # 6.91 mm board. A 50 N spike used to stop this horizontal slide.
        from as_pictured.newton.controller import Controller, load

        p = Controller(load(Path(os.environ["ASP_NEWTON_BOARDS"]) / "oi_0271"), "linear140",
                       SimpleNamespace(send=lambda _: None), None, threading.Event())
        w = p.sim.world
        board = "cutting_board-1-1"
        poses = {k: np.r_[-2.-i, 1., .1, v[3:]] for i, (k, v) in enumerate(w.meta["start"].items())}
        poses[board] = [-.128312, -.043938, .743448, -.707108, -.000310, -.000310, -.707106]
        q = [-.2606722, .6096929, .3492355, -2.2015727, -.514311, 2.73522, -.2814178, .025, .025]
        w.place(q, poses)
        p.target[:] = p.sim.q[:9] = q
        p.arm.read()
        with p.lock:
            for _ in range(25):
                p.advance()
            points = [[x / 1000, -.045, .013, 0.] for x in [34, *range(30, -219, -8)]]
            job = p.submit("move_xyzyaw", {"points": points})
            peak = 0.
            while p.job:
                p.advance()
                peak = max(peak, p.force)
        self.assertEqual(job["result"].motion, "completed")
        self.assertLess(peak, 35.)
        xyz = p.snapshot()["poses"][board][:3]
        np.testing.assert_allclose(xyz, [-.375, -.044, .74345], atol=.005)

    def test_finger_through_handle_but_not_board(self):
        from as_pictured.newton.controller import Controller, load

        for task in ("oi_0326", "oi_0271"):
            with self.subTest(task=task):
                p = Controller(load(Path(os.environ["ASP_NEWTON_BOARDS"]) / task), "linear140",
                               SimpleNamespace(send=lambda _: None), None, threading.Event())
                w = p.sim.world
                poses = {k: np.r_[-2.-i, 1., .1, v[3:]] for i, (k, v) in enumerate(w.meta["start"].items())}
                # Board pose and 26 mm grasp from oi_0326. One finger enters
                # the triangular hole, the other descends outside the board.
                poses["cutting_board-1-1"] = [.20032, -.12694, .74346, .69917, .1056, .1056, .69917]
                w.place(w.meta["home"], poses)
                with p.lock:
                    def run(tool, **kwargs):
                        job = p.submit(tool, kwargs)
                        while p.job:
                            p.advance()
                        return job["result"].motion

                    run("gripper", width=.026)
                    for x, expected in ((.043, "completed"), (.102, "stalled")):
                        points = [[x, -.1094, z, 107.] for z in (.10, .030, .0125)]
                        self.assertEqual(run("move_xyzyaw", points=points), expected)


@unittest.skipUnless(os.getenv("ASP_NEWTON_RINGS"), "needs both exported tape scenes")
class TestTape(unittest.TestCase):
    def test_open_bore_and_push(self):
        from as_pictured.newton.controller import Controller, load

        for task in ("oi_0477", "oi_0757"):
            with self.subTest(task=task):
                p = Controller(load(Path(os.environ["ASP_NEWTON_RINGS"]) / task), "linear140",
                               SimpleNamespace(send=lambda _: None), None, threading.Event())
                w = p.sim.world
                tape = "tape-1-1"
                pen = "pen-1-1"
                self.assertEqual(len(w.meta["bodies"][tape]["collision"]), 24)
                # Drop the real marker vertically into the bore, with other objects out of the way.
                poses = {k: np.r_[-2.-i, 1., .1, v[3:]] for i, (k, v) in enumerate(w.meta["start"].items())}
                poses[tape] = [.1, 0., .747, 0., 0., 0., 1.]
                poses[pen] = [.1, 0., .765, 2**-.5, 0., 0., 2**-.5]
                w.place(w.meta["home"], poses)
                for _ in range(25):
                    p.advance()
                state = p.snapshot()["poses"]
                pen_z = state[pen][2]
                self.assertLess(pen_z, .743)
                self.assertGreater(pen_z, .738)
                # Reset and push the rim with one open finger. Keep the same free joints.
                poses[pen] = [-1., 1., .1, *poses[pen][3:]]
                w.place(w.meta["home"], poses)
                p.sim.a.joint_qd.zero_()
                p.arm.read()
                with p.lock:
                    for _ in range(125):
                        p.advance()
                    start = p.snapshot()["poses"][tape][0]
                    # Approach in 10 mm increments. A single full-speed sweep can trip the wrist limit.
                    points = [[0., .07, .21, 0], [0., .07, .014, 0]]
                    points.extend([[i / 100, .07, .014, 0] for i in range(1, 11)])
                    job = p.submit("move_xyzyaw", dict(points=points))
                    for _ in range(len(job["path"]) + 300):
                        p.advance()
                        if p.job is None:
                            break
                    self.assertEqual(job["result"].motion, "completed")
                    shift = p.snapshot()["poses"][tape][0] - start
                    print(task, "marker z", pen_z, "tape shift", shift)
                    self.assertGreater(shift, .03)
