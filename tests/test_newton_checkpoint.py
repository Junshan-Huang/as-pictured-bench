"""Offline continuation tests on the original OrganizeIt physics fixture."""

import os
from pathlib import Path
from tempfile import TemporaryDirectory
import threading
from types import SimpleNamespace
import unittest

import numpy as np


@unittest.skipUnless(os.getenv("ASP_NEWTON_ASSETS"), "needs Newton oi_0930 export")
class TestEndpoint(unittest.TestCase):
    def setUp(self):
        from as_pictured.newton import checkpoint
        self.ck = checkpoint
        self.folder = Path(os.environ["ASP_NEWTON_ASSETS"]) / "oi_0930"
        self.signature = checkpoint.identity(self.folder, {})
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.path = Path(temp.name) / "endpoint.npz"

    def new(self, source=None):
        from as_pictured.newton.controller import load
        return self.ck.RecordingController(load(self.folder), "linear140",
            SimpleNamespace(send=lambda _: None), None, threading.Event(), endpoint=source)

    def compare(self, p, count):
        row = p.snapshot()
        self.ck.save(self.path, self.signature, row.pop("endpoint"), p.tick/250)
        with self.assertRaisesRegex(ValueError, "does not match"):
            self.ck.read(self.path, dict(self.signature, task="other"))
        resumed = self.new(self.ck.read(self.path, self.signature))
        first = resumed.snapshot()
        for key in ("q", "poses", "state", "moving"):
            self.assertEqual(row[key], first[key])
        with p.lock, resumed.lock:
            for _ in range(count):
                p.advance()
                resumed.advance()
                for name in ("joint_q", "joint_qd"):
                    np.testing.assert_array_equal(getattr(p.sim.a, name).numpy(),
                                                  getattr(resumed.sim.a, name).numpy())
                self.assertEqual(p.job is None, resumed.job is None)
            np.testing.assert_array_equal(p.data.qacc_warmstart, resumed.data.qacc_warmstart)
        return resumed

    def test_moving_and_stopped(self):
        p = self.new()
        p.submit("move_j", dict(points=[[.32, -.4, 0, -2, 0, 1.6, .7854]]))
        for _ in range(87):
            p.advance()
        self.assertTrue(p.job)
        self.compare(p, len(p.job["path"]) + 80)
        self.assertIsNone(p.job)
        self.compare(p, 250)

    def test_gripper(self):
        p = self.new()
        p.submit("gripper", dict(width=.01))
        for _ in range(19):
            p.advance()
        self.compare(p, 250)

    def test_loaded_grasp(self):
        p = self.new()
        w = p.sim.world
        q = np.array([.24693385, -.43587145, .11100859, -2.59086609, .05615988,
                      2.15662217, 1.10196376, .0250057, .0250057])
        w.place(q, w.meta["start"])
        p.target[:] = p.sim.q[:9] = q
        p.arm.read()
        with p.lock:
            for _ in range(25):
                p.advance()
            for tool, args in [
                ("move_xyzyaw", dict(points=[[.181, -.117, .1, -66.3], [.181, -.117, .013, -66.3]])),
                ("gripper", dict(width=0.)),
                ("move_xyzyaw", dict(points=[[.181, -.117, .1, -66.3]])),
            ]:
                p.submit(tool, args)
                while p.job:
                    p.advance()
        self.assertEqual(len(p.touching()), 2)
        resumed = self.compare(p, 250)
        self.assertEqual(len(resumed.touching()), 2)

    def test_early_stall_uses_history_before_cut(self):
        p = self.new()
        p.submit("move_j", dict(points=[[.32, -.4, 0, -2, 0, 1.6, .7854]]))
        for _ in range(80):
            p.advance()
        self.ck.save(self.path, self.signature, p.snapshot()["endpoint"], p.tick/250)
        resumed = self.new(self.ck.read(self.path, self.signature))
        for control in (p, resumed):
            control.advance()
            control.backtrack(51., control.tick - control.job["start"])
        np.testing.assert_array_equal(p.job["path"], resumed.job["path"])
