"""Newton rigid-body simulation for OrganizeIt."""

import newton as nt

from .world import World

DT = 0.002


class Dynamics:
    def __init__(self, folder):
        self.world = w = World(folder, False, "cpu")
        self.control = w.model.control()
        self.a = w.state
        self.b = w.model.state()
        self.solver = nt.solvers.SolverMuJoCo(
            w.model,
            use_mujoco_cpu=True,
            enable_multiccd=True,
            iterations=30,
            cone="elliptic",
            impratio=100,
            integrator="implicitfast",
        )
        m = self.solver.mj_model
        assert m.body_gravcomp.sum() > 0
        m.geom_solref[:] = [0.005, 1.0]
        # Newton passes a 10 cm proximity band to MuJoCo. Only physical contacts are needed.
        m.geom_gap[:] = 0.0
        m.geom_condim[:] = 6
        m.geom_friction[:, 1:] = [0.003, 0.001]
        self.q = self.control.joint_target_q.numpy()
        self.qd = self.control.joint_target_qd.numpy()

    def step(self):
        self.solver.step(self.a, self.b, self.control, None, DT)
        self.a, self.b = self.b, self.a

    def snapshot(self):
        return self.a.joint_q.numpy().copy()
