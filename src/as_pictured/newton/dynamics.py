"""Newton rigid-body simulation for OrganizeIt."""

import mujoco
import newton as nt

from .world import World

DT = 0.002
FRICTION_MIX = mujoco.mjtFricMix.mjFRICMIX_GEOMETRIC
# Impedance grows from zero to 0.95 over 1 mm. Bend the curve at 0.1 mm
# so that resistance builds well before the end of the compliant layer.
CONTACT_ONSET = 0.
CONTACT_MIDPOINT = .1
IMPEDANCE_RATIO = 100
NOSLIP_ITERATIONS = 10
NOSLIP_TOLERANCE = 1e-11


def configure_contacts(m):
    # Start each normal constraint continuously at first touch. With a
    # nonzero onset, sliding friction can repeatedly unload the support
    # and switch it back on with a large force at almost zero overlap.
    m.geom_solimp[:, 0] = CONTACT_ONSET
    m.geom_solimp[:, 3] = CONTACT_MIDPOINT
    m.opt.fricmix = FRICTION_MIX
    # Resolve static tangential loads without soft-constraint creep.
    # Keep Coulomb limits active on every surface.
    m.opt.noslip_iterations = NOSLIP_ITERATIONS
    m.opt.noslip_tolerance = NOSLIP_TOLERANCE
    m.geom_solref[:] = [0.005, 1.0]
    # Newton supplies a 10 cm proximity band. Only physical contacts are needed.
    m.geom_gap[:] = 0.
    m.geom_condim[:] = 6
    m.geom_friction[:, 1:] = [0.003, 0.001]


class Dynamics:
    def __init__(self, folder, *, world=World):
        self.world = w = world(folder, False, "cpu")
        self.control = w.model.control()
        self.a = w.state
        self.b = w.model.state()
        self.solver = nt.solvers.SolverMuJoCo(
            w.model,
            use_mujoco_cpu=True,
            enable_multiccd=True,
            iterations=30,
            cone="elliptic",
            impratio=IMPEDANCE_RATIO,
            integrator="implicitfast",
        )
        m = self.solver.mj_model
        assert m.body_gravcomp.sum() > 0
        configure_contacts(m)
        self.q = self.control.joint_target_q.numpy()
        self.qd = self.control.joint_target_qd.numpy()

    def step(self):
        self.solver.step(self.a, self.b, self.control, None, DT)
        self.a, self.b = self.b, self.a

    def snapshot(self):
        return self.a.joint_q.numpy().copy()
