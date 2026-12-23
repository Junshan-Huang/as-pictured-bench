"""Build a Newton model with an articulated Linear140 and the original convex parts."""

import json

import newton as nt
import numpy as np
import warp as wp
from scipy.spatial.transform import Rotation


# Joint-side rotor inertia in kg m², following MuJoCo Menagerie's Panda.
# Pinocchio's link inertias and the two linear fingers do not include this.
ARMATURE = 0.1


def xf(v):
    return wp.transform(wp.vec3(*v[:3]), wp.quat(*Rotation.from_quat(v[3:]).as_quat()))


def matrix(a):
    return wp.mat33(*np.asarray(a).flatten().tolist())


def add_shapes(b, i, data, arrays, render):
    base = xf(data["pose"]) if i == -1 else wp.transform_identity()

    def loc(s):
        return wp.transform_multiply(base, xf(s["pose"]))

    for s in data["collision"]:
        cfg = b.ShapeConfig(density=0, mu=s["mu"], restitution=s["restitution"], is_visible=False)
        if "box" in s:
            x, y, z = s["box"]
            b.add_shape_box(i, xform=loc(s), hx=x, hy=y, hz=z, cfg=cfg)
        elif "cylinder" in s:
            r, h = s["cylinder"]
            ry = wp.transform(wp.vec3(), wp.quat(0.0, 0.70710678, 0.0, 0.70710678))
            b.add_shape_cylinder(i, xform=wp.transform_multiply(loc(s), ry), radius=r, half_height=h, cfg=cfg)
        else:
            hull = nt.Mesh(arrays[s["vertices"]], arrays[s["faces"]].flatten(), compute_inertia=False)
            b.add_shape_convex_hull(i, mesh=hull, xform=loc(s), cfg=cfg)
    if not render:
        return
    cfg = b.ShapeConfig(density=0, has_shape_collision=False, has_particle_collision=False)
    for s in data["visual"]:
        uv = texture = None
        if "texture" in s:
            uv = arrays[s["uv"]]
            uv[:, 1] = 1 - uv[:, 1]
            texture = arrays[s["texture"]]
        mesh = nt.Mesh(
            arrays[s["vertices"]],
            arrays[s["faces"]].flatten(),
            normals=arrays[s["normals"]],
            uvs=uv,
            texture=texture,
            color=s["color"],
            roughness=s["roughness"],
            metallic=s["metallic"],
            compute_inertia=False,
        )
        b.add_shape_mesh(i, xform=loc(s), mesh=mesh, color=tuple(s["color"]), cfg=cfg)


class World:
    def __init__(self, folder, render=True, device="cuda:0", *, ground_color=0.64):
        self.folder = folder
        self.meta = json.loads((folder / "scene.json").read_text())
        bodies = self.meta["bodies"]
        b = nt.ModelBuilder()
        nt.solvers.SolverMuJoCo.register_custom_attributes(b)
        b.add_urdf(
            str(folder / "panda.urdf"),
            xform=xf(bodies["panda_link0"]["pose"]),
            floating=False,
            collapse_fixed_joints=False,
            enable_self_collisions=False,
        )
        self.links = {label.split("/")[-1]: i for i, label in enumerate(b.body_label)}
        assert len(b.joint_q) == 9
        b.custom_attributes["mujoco:gravcomp"].values.update(dict.fromkeys(self.links.values(), 1.0))
        b.joint_q[:] = self.meta["home"]
        b.joint_target_q[:] = b.joint_q
        b.joint_armature[:7] = [ARMATURE] * 7
        b.joint_target_ke[:] = [1500.0] * 7 + [400.0] * 2
        b.joint_target_kd[:] = [85.0] * 7 + [20.0] * 2
        b.joint_effort_limit[:] = [87.0] * 4 + [12.0] * 3 + [10.0] * 2
        b.joint_target_mode[:] = [int(nt.JointTargetMode.POSITION_VELOCITY)] * 9
        self.slots = list(self.meta["start"])
        self.ids = {}
        for name, data in bodies.items():
            if name in self.slots:
                i = b.add_body(
                    label=name,
                    xform=xf(self.meta["start"][name]),
                    mass=data["mass"],
                    inertia=matrix(data["inertia"]),
                    com=wp.vec3(*data["com"]),
                    lock_inertia=True,
                )
                self.ids[name] = i
            elif name in self.links:
                i = self.links[name]
                b.body_mass[i] = data["mass"]
                b.body_inv_mass[i] = 1 / data["mass"]
                b.body_com[i] = wp.vec3(*data["com"])
                b.body_inertia[i] = matrix(data["inertia"])
                b.body_inv_inertia[i] = matrix(np.linalg.inv(data["inertia"]))
            else:
                assert name in ("table", "pedestal"), name
                i = -1
            with np.load(folder / (name + ".npz")) as arrays:
                add_shapes(b, i, data, arrays, render)
        assert list(self.ids) == self.slots
        b.add_shape_box(
            -1, xform=xf([0, 0, -0.02, 0, 0, 0, 1]), hx=10, hy=10, hz=0.02, color=(ground_color,) * 3
        )
        self.model = b.finalize(device=device)
        self.state = self.model.state()
        self.place(self.meta["home"], self.meta["start"])
        actual = self.state.body_q.numpy()
        for name, i in self.links.items():
            if name in bodies:
                assert np.linalg.norm(actual[i, :3] - bodies[name]["pose"][:3]) < 1e-5, (
                    name,
                    actual[i],
                    bodies[name]["pose"],
                )
        assert np.allclose(
            actual[list(self.ids.values()), :3], np.array(list(self.meta["start"].values()))[:, :3], atol=1e-5
        )

    def place(self, q, poses):
        coords = np.concatenate([q, *[poses[s] for s in self.slots]]).astype(np.float32)
        self.state.joint_q.assign(coords)
        nt.eval_fk(self.model, self.state.joint_q, self.state.joint_qd, self.state)
