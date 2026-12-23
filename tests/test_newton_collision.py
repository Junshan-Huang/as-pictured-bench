"""Direct collision checks using two recorded Set B forearm configurations."""

import os
from pathlib import Path
import unittest

import numpy as np


@unittest.skipUnless(os.getenv("ASP_NEWTON_ASSETS"), "needs exported Newton assets")
class TestPandaCollision(unittest.TestCase):
    def test_folded_hand_and_crossed_links(self):
        import mujoco

        from as_pictured.newton.dynamics import Dynamics

        # The Panda and Linear140 are shared by all tasks. Use the standard test fixture.
        sim = Dynamics(Path(os.environ["ASP_NEWTON_ASSETS"]) / "oi_0930")
        m, d = sim.solver.mj_model, sim.solver.mj_data

        def geoms(name):
            return np.flatnonzero(m.geom_bodyid == m.body("panda_panda_" + name).id)

        def gap(q, other):
            d.qpos[:7] = q
            mujoco.mj_fwdPosition(m, d)
            pairs = [(i, j) for i in geoms("link5") for j in geoms(other)]
            signed = min(mujoco.mj_geomDistance(m, d, i, j, .1, None) for i, j in pairs)
            touching = any((i, j) in pairs or (j, i) in pairs for i, j in d.contact.geom)
            return signed, touching

        # Sol oi_0568 action 68. Actual surface clearance is 24.2 mm.
        signed, contact = gap([2.84335, -1.70422, -1.47524, -1.73971, -.85802, .25515, -1.02127], "hand")
        self.assertAlmostEqual(signed, .0242, delta=.004)
        self.assertFalse(contact)

        # Action 41 requests a true self-intersection. Preserve contact filtering.
        signed, contact = gap([1.36432, -.33558, -1.56499, -3.02764, -1.25043, 2.78726, .24503], "link1")
        self.assertLess(signed, -.03)
        self.assertTrue(contact)
