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
        result, _ = self.move("move_xyzyaw", points=[[.4735, .277, .16, -51], [.4735, .277, .03, -51]])
        self.assertEqual((result.motion, result.waypoint), ("stalled", 2))
        retreat, = [e for e in self.events if e.kind == "motion.backtrack"]
        self.assertGreaterEqual(retreat.data["force_n"], 50.)
        self.assertEqual(retreat.tick - retreat.data["source_tick"], 25)
        self.assertGreater(p.measure()["xyz"][2], .14)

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
