"""Force balance on a free sliding block, independent of robot and task assets."""

import importlib.util
import unittest

import numpy as np


@unittest.skipUnless(importlib.util.find_spec("newton"), "needs the Newton environment")
class TestSlidingFriction(unittest.TestCase):
    def test_horizontal_push(self):
        import mujoco as mj

        from as_pictured.newton.dynamics import DT, IMPEDANCE_RATIO, configure_contacts

        # A horizontal carriage with a finite-mass position drive. The free
        # block rests on the floor. No applied forces or pose overwrites.
        # Columns are mass, speed, floor/block/pusher material coefficients,
        # and whether the pusher is also free to move vertically.
        for mass, speed, floor, block, tip, floating in (
            (.4, .1, .25, 1., 0., False), (.4, .1, .25, 1., .36, False),
            (.4, .1, .25, 1., .36, True), (.12, .035, .0625, 1., .36, True),
            (.55, .15, .64, 1., .36, True), (.55, .15, .5, 1.2, .3, False),
        ):
            mu = np.sqrt(floor * block)
            with self.subTest(mass=mass, mu=mu, speed=speed, floating=floating, tip=tip):
                guide = '<joint type="slide" axis="0 0 1"/>' if floating else ''
                model = mj.MjModel.from_xml_string(f"""
                <mujoco>
                  <option timestep="{DT}" cone="elliptic" impratio="{IMPEDANCE_RATIO}"
                          integrator="implicitfast" iterations="30"/>
                  <worldbody>
                    <geom type="box" size="1.5 .4 .03" pos="0 0 -.03" friction="{floor}"/>
                    <body pos="0 0 .006">
                      <freejoint/>
                      <geom type="box" size=".1 .07 .006" mass="{mass}" friction="{block}"/>
                    </body>
                    <body pos="-.108 0 .006" gravcomp="1">
                      {guide}
                      <joint name="slide" type="slide" axis="1 0 0"/>
                      <geom type="box" size=".008 .007 .00264" mass="3" friction="{tip}"/>
                    </body>
                  </worldbody>
                  <actuator><position joint="slide" kp="3000" kv="{2*np.sqrt(3000*3)}"/></actuator>
                </mujoco>""")
                configure_contacts(model)
                data = mj.MjData(model)
                steady = []
                # Worst-case steady resistance with downward shear at its
                # Coulomb limit, plus headroom for the initial acceleration.
                bound = mu * mass * 9.81 / (1 - mu * np.sqrt(block * tip))
                for i in range(round(6 / DT)):
                    # Ramp speed over 0.2 s, then drive at constant speed.
                    t = max(0., i * DT - .1)
                    x = t - .1 if t > .2 else .5 * (t - np.sin(5 * np.pi * t) / (5 * np.pi))
                    data.ctrl[0] = speed * x
                    mj.mj_step(model, data)
                    self.assertLess(abs(data.qfrc_constraint[-1]), 2 * bound)
                    if data.time >= 5:
                        # Resolve the force on the block at each interface.
                        support = 0.
                        side_z = 0.
                        for j, c in enumerate(data.contact):
                            f = np.zeros(6)
                            mj.mj_contactForce(model, data, j, f)
                            z = (f[:3] @ c.frame.reshape(3, 3))[2] * (1 if c.geom[1] == 1 else -1)
                            if 0 in c.geom:
                                support += z
                            else:
                                side_z += z
                        steady.append([-data.qfrc_constraint[-1], data.qvel[0], support, side_z])
                force, velocity, support, side_z = np.array(steady).T
                # Check every sample. A mean alone can hide contact chatter.
                np.testing.assert_allclose(velocity, speed, rtol=.02)
                np.testing.assert_allclose(support + side_z, mass * 9.81, rtol=.02)
                np.testing.assert_allclose(force, mu * support, rtol=.02)
                if floating or not tip:
                    np.testing.assert_allclose(force, mu * mass * 9.81, rtol=.02)

    def test_static_friction(self):
        import mujoco as mj

        from as_pictured.newton.dynamics import DT, IMPEDANCE_RATIO, configure_contacts

        # A horizontal force through the center of mass, with no pusher contact.
        mass, mu = .4, .5
        model = mj.MjModel.from_xml_string(f"""
        <mujoco>
          <option timestep="{DT}" cone="elliptic" impratio="{IMPEDANCE_RATIO}"
                  integrator="implicitfast" iterations="30"/>
          <worldbody>
            <geom type="box" size="1 .4 .03" pos="0 0 -.03" friction="{mu**2}"/>
            <body pos="0 0 .01">
              <freejoint/>
              <geom type="box" size=".1 .07 .01" mass="{mass}" friction="1"/>
            </body>
          </worldbody>
        </mujoco>""")
        configure_contacts(model)
        data = mj.MjData(model)
        mj.mj_step(model, data, nstep=round(1 / DT))
        limit = mu * mass * 9.81
        data.xfrc_applied[1, 0] = .8 * limit
        mj.mj_step(model, data, nstep=round(10 / DT))
        self.assertLess(abs(data.qpos[0]), .0001)
        data.xfrc_applied[1, 0] = 1.2 * limit
        mj.mj_step(model, data, nstep=round(.2 / DT))
        self.assertAlmostEqual(data.qvel[0], .2 * limit / mass * .2, delta=.005)
