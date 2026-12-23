"""Offline regression on the original oi_0401 export, without rendering or model calls."""

import os
from pathlib import Path
import threading
from types import SimpleNamespace
import unittest

import numpy as np


@unittest.skipUnless(os.getenv("ASP_NEWTON_YAM"), "needs exported oi_0401 and the YAM station")
class TestYam(unittest.TestCase):
    def controller(self, endpoint=None):
        from as_pictured.newton.yam import YamController, load

        sim = load(Path(os.environ["ASP_NEWTON_YAM"]))
        return YamController(sim, "yam", SimpleNamespace(send=lambda _: None), None,
                             threading.Event(), endpoint=endpoint)

    def test_station_motion_and_resume(self):
        from as_pictured.newton.yam import YamEpisode, OPEN

        p = self.controller()
        w = p.sim.world
        np.testing.assert_allclose(w.bases["right"] - w.bases["left"], [.61, 0, 0], atol=1e-7)
        # Each arm excludes self collisions within its nine links only.
        m = p.model
        self.assertEqual(m.nexclude, 72)
        for pair in m.exclude_signature:
            a, b = m.body(pair >> 16).name, m.body(pair & 65535).name
            self.assertEqual(a.split("_")[0], b.split("_")[0])
        np.testing.assert_allclose(-m.actuator_biasprm[:16, 1], ([80]*3 + [10]*3 + [5000]*2)*2)
        initial = p.snapshot()["state"]
        self.assertEqual(set(YamEpisode.public_state(initial)), {"joint_pos", "left", "right"})
        with self.assertRaises(ValueError):
            p.solve_ik(0, 0, .1, yaw=0)
        target = initial["joint_pos"].copy()
        target[0], target[6] = .3, .25
        job = p.submit("move_j", dict(points=[target]))
        with p.lock:
            for _ in range(40):
                p.advance()
            cut = p.snapshot()
            self.assertTrue(cut["moving"])
            resumed = self.controller(cut["endpoint"])
            first = resumed.snapshot()
            for key in ("q", "state", "poses", "moving"):
                self.assertEqual(first[key], cut[key])
            with resumed.lock:
                for _ in range(len(job["path"]) + 125):
                    p.advance()
                    resumed.advance()
            self.assertEqual(job["result"].motion, "completed")
            self.assertIsNone(resumed.job)
            for name in ("joint_q", "joint_qd"):
                np.testing.assert_array_equal(getattr(p.sim.a, name).numpy(), getattr(resumed.sim.a, name).numpy())
            final = p.snapshot()["state"]
            np.testing.assert_allclose(final["joint_pos"], target, atol=.005)
            self.assertAlmostEqual(final["width"], OPEN * .25, places=4)
            self.assertFalse(final["left_contact"] or final["right_contact"])
