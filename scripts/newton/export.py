"""Export SAPIEN geometry once. No SAPIEN imports in the Newton runtime."""

import argparse
import hashlib
import json
import time
import tomllib
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import sapien
from PIL import Image
from scipy.spatial import ConvexHull
from sapien.wrapper.urdf_exporter import export_kinematic_chain_urdf
from simple_rua_envs.panda.robot import PANDA, observe

from as_pictured import ROOT
from as_pictured.env import make
from as_pictured.sources.organizeit import SET_B_DIGEST


def pose(p):
    return np.r_[p.p, p.q[1:], p.q[0]].tolist()


def ring_parts(inner_radius, outer_radius, height):
    """An open bore and two flat faces. Each convex wedge spans 15 degrees."""
    if not 0 < inner_radius < outer_radius or height <= 0:
        raise ValueError("Invalid ring dimensions")
    for i in range(24):
        vertices = np.array([
            [r * np.cos(a), r * np.sin(a), z]
            for a in (i * np.pi / 12, (i + 1) * np.pi / 12)
            for r in (inner_radius / 1000, outer_radius / 1000)
            for z in (-height / 2000, height / 2000)
        ], dtype=np.float32)
        yield vertices


def board_parts(vertices, faces):
    """Preserve the rounded triangular handle in the flat XZ board."""
    xz = vertices[:, [0, 2]]
    top = vertices[:, 1] > vertices[:, 1].max() - 1e-6
    patches = [xz[tri] for tri in faces if top[tri].all()]
    if not patches:
        raise ValueError("Missing planar top on the cutting board")
    # Combine adjacent top triangles only if the convex union adds no area.
    for i, patch in enumerate(patches):
        j = i + 1
        while j < len(patches):
            other = patches[j]
            merged = np.unique(np.vstack((patch, other)), axis=0)
            if len(merged) == len(patch) + len(other) - 2 and np.isclose(
                ConvexHull(merged).volume, ConvexHull(patch).volume + ConvexHull(other).volume,
                rtol=1e-6, atol=1e-11,
            ):
                patch = merged
                patches.pop(j)
                j = i + 1
            else:
                j += 1
        # Include both faces and the 1.1 mm bevel of the outside rim.
        mask = np.linalg.norm(xz[:, None] - patch, axis=2).min(axis=1) < .0013
        yield np.unique(vertices[mask], axis=0)


def sliced_hulls(vertices, faces, cuts):
    """Clip a mesh into sections along its local Y axis, retaining cut edges."""
    edges = vertices[faces[:, [0, 1, 2, 0]]]
    a = edges[:, :-1].reshape(-1, 3)
    b = edges[:, 1:].reshape(-1, 3)
    if any(y <= x for x, y in zip(cuts, cuts[1:])):
        raise ValueError("Mesh cuts must be strictly increasing")
    previous = vertices[:0]
    lower = -np.inf
    for upper in (*cuts, np.inf):
        cross = (a[:, 1] < upper) & (b[:, 1] > upper)
        delta = b[cross] - a[cross]
        rim = a[cross] + delta * ((upper - a[cross, 1]) / delta[:, 1])[:, None]
        original = vertices[(vertices[:, 1] >= lower) & (vertices[:, 1] <= upper)]
        part = np.unique(np.vstack((previous, original, rim)), axis=0)
        yield part[ConvexHull(part).vertices]
        previous, lower = rim, upper


def hull_faces(vertices):
    hull = ConvexHull(vertices)
    faces = hull.simplices.copy()
    a, b, c = vertices[faces].transpose(1, 0, 2)
    reverse = np.sum(np.cross(b - a, c - a) * hull.equations[:, :3], axis=1) < 0
    faces[reverse] = faces[reverse, ::-1]
    return faces


def save_body(out, ent, *, ring=None, collision_type=None, cuts_mm=None):
    arrays = {}

    def put(a):
        key = f"a{len(arrays)}"
        arrays[key] = a
        return key

    visual, collision = [], []
    for shape in ent.find_component_by_type(sapien.render.RenderBodyComponent).render_shapes:
        scale = getattr(shape, "scale", None)
        if hasattr(shape, "half_size"):
            scale = shape.half_size
        if hasattr(shape, "radius"):
            scale = [shape.half_length, shape.radius, shape.radius]
        for part in shape.parts:
            m = part.material
            row = {
                "pose": pose(shape.local_pose),
                "color": m.base_color[:3],
                "roughness": m.roughness,
                "metallic": m.metallic,
                "vertices": put(part.vertices * np.asarray(scale, np.float32)),
                "faces": put(part.triangles),
                "normals": put(part.get_vertex_normal()),
            }
            tex = m.base_color_texture
            if tex:
                im = Image.fromarray(tex.download()[:, :, :3])
                im.thumbnail((4096, 2048) if ent.name == "table" else (2048, 2048), Image.Resampling.LANCZOS)
                row.update(uv=put(part.get_vertex_uv()), texture=put(np.asarray(im)))
                if not tex.is_srgb:
                    raise ValueError(f"Expected sRGB base color on {ent.name}")
                maps = {}
                for kind in ("roughness", "metallic", "normal"):
                    source = getattr(m, kind + "_texture")
                    if source:
                        pixels = source.download()
                        name = hashlib.sha256(pixels.tobytes()).hexdigest() + ".png"
                        if not (out / name).exists():
                            Image.fromarray(pixels).save(out / name, compress_level=1)
                        maps[kind] = name
                row["maps"] = maps
            visual.append(row)
    (body,) = [b for b in ent.components if hasattr(b, "collision_shapes")]
    if ring or collision_type or cuts_mm:
        if collision_type == "board":
            mesh, = visual
            parts = board_parts(arrays[mesh["vertices"]], arrays[mesh["faces"]])
            local_pose = mesh["pose"]
        elif cuts_mm:
            poses = {tuple(mesh["pose"]) for mesh in visual}
            if len(poses) != 1:
                raise ValueError("Sectioned meshes must share a local frame")
            local_pose = visual[0]["pose"]
            parts = (part for mesh, cuts in zip(visual, cuts_mm, strict=True)
                     for part in sliced_hulls(arrays[mesh["vertices"]], arrays[mesh["faces"]],
                                              [y / 1000 for y in cuts]))
        elif ring:
            parts = ring_parts(**ring)
            local_pose = [0, 0, 0, 0, 0, 0, 1]
        else:
            raise ValueError(f"Unknown collision type {collision_type!r}")
        mat = body.collision_shapes[0].physical_material
        for vertices in parts:
            collision.append(dict(pose=local_pose, mu=mat.dynamic_friction,
                                  restitution=mat.restitution, vertices=put(vertices), faces=put(hull_faces(vertices))))
    else:
        for shape in body.collision_shapes:
            mat = shape.physical_material
            row = {"pose": pose(shape.local_pose), "mu": mat.dynamic_friction, "restitution": mat.restitution}
            if hasattr(shape, "half_size"):
                row.update(box=shape.half_size.tolist())
            elif hasattr(shape, "radius"):
                row.update(cylinder=[shape.radius, shape.half_length])
            else:
                row.update(vertices=put(shape.vertices * shape.scale), faces=put(shape.triangles))
            collision.append(row)
    data = {"visual": visual, "collision": collision, "pose": pose(ent.pose)}
    if hasattr(body, "mass"):
        com = body.cmass_local_pose
        r = com.to_transformation_matrix()[:3, :3]
        data.update(com=com.p.tolist(), mass=body.mass, inertia=(r @ np.diag(body.inertia) @ r.T).tolist())
    np.savez(out / (ent.name + ".npz"), **arrays)
    return data


def robot(path):
    xml = ET.parse(PANDA)
    for link in xml.findall("link"):
        for geom in link.findall("visual") + link.findall("collision"):
            link.remove(geom)
    for j in xml.findall("joint"):
        if j.get("type") == "prismatic":
            j.find("limit").set("upper", "0.07")
            if j.find("mimic") is not None:
                j.remove(j.find("mimic"))
    xml.write(path)


def export(task, out, episode, frames, *, set_b=False):
    if set_b and episode:
        raise ValueError("Set B requires fresh layouts without recorded poses")
    out.mkdir(parents=True, exist_ok=not set_b)
    e = make(task, set_b=set_b)
    objects = e.scene.objects

    def poses():
        return {k: pose(o.entity.pose) for k, o in objects.items()}

    goal = poses()
    obs = observe(e.scene.scene, e.camera)
    Image.fromarray(obs).save(out / "sapien_goal.png")
    assets = tomllib.loads((ROOT / "configs/organizeit_assets.toml").read_text())
    items = json.loads((e.directory / "messy.json").read_text())["items"]
    overrides = {i["slot"]: dict(ring=assets["newton_ring_mm"].get(i["asset_id"]),
                                cuts_mm=assets["newton_hull_cuts_mm"].get(i["asset_id"]),
                                collision_type=assets["newton_collision"].get(i["asset_id"])) for i in items}
    info = {
        ent.name: save_body(out, ent, **overrides.get(ent.name, {}))
        for ent in e.scene.scene.entities
        if ent.name != "ground" and ent.find_component_by_type(sapien.render.RenderBodyComponent)
    }
    robot(out / "panda.urdf")
    (out / "planner.urdf").write_text(export_kinematic_chain_urdf(e.arm, force_fix_root=True))
    rig = dict(robot=e.spec.robot, joint_names=e.spec.metadata["joint_names"],
               joint_order=[f"joint_{j.child_link.index}" for j in e.arm.active_joints],
               tip=f"link_{e.arm.find_link_by_name('panda_hand_tcp').index}",
               table=e.scene.table)
    (out / "rig.json").write_text(json.dumps(rig, indent=2))
    if episode:
        raw = episode / "raw/poses.jsonl"
        with raw.open() as f:
            samples = [json.loads(line) for line in f]
        moving = [s for s in samples if s["moving"]]
        assert len(moving) >= frames
        rows = [samples[0]] + [moving[i] for i in np.linspace(0, len(moving) - 1, frames, dtype=int)]
    else:
        rows = []

    def set_state(s):
        e.arm.qpos = s["state"]["joints"] + s["state"]["finger_joints"]
        for name, v in s["poses"].items():
            objects[name].entity.set_pose(sapien.Pose(v[:3], v[3:]))

    if rows:
        set_state(rows[0])
    else:
        for i in json.loads((e.directory / "messy.json").read_text())["items"]:
            objects[i["slot"]].set_pose(sapien.Pose(np.array(i["transform"])))
    start = poses()
    meta = {"bodies": info, "goal": goal, "start": start, "home": e.arm.qpos.tolist()}
    if set_b:
        from as_pictured.newton.set_b import verify_export
        meta.update(set_b=SET_B_DIGEST, asset_ids={i["slot"]: i["asset_id"] for i in items})
        verify_export(e.directory, meta)
    (out / "scene.json").write_text(json.dumps(meta, indent=2))
    Image.fromarray(observe(e.scene.scene, e.camera)).save(out / "sapien_start.png")
    if rows:
        np.savez(
            out / "motion.npz",
            q=[s["state"]["joints"] + s["state"]["finger_joints"] for s in rows[1:]],
            **{k: [np.array(s["poses"][k])[[0, 1, 2, 4, 5, 6, 3]] for s in rows[1:]] for k in start},
        )
        for s in rows[1:11]:
            set_state(s)
            observe(e.scene.scene, e.camera)
        timings = []
        for s in rows[1:]:
            t = time.perf_counter()
            set_state(s)
            observe(e.scene.scene, e.camera)
            timings.append((time.perf_counter() - t) * 1000)
        np.savetxt(out / "sapien_ms.txt", timings)
        print(task, "SAPIEN", 1000 / np.mean(timings), np.percentile(timings, [50, 95, 99]))
    e.close()


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("output", type=Path)
    p.add_argument("--set-b", action="store_true", help="Export the approved reorientation layouts")
    p.add_argument("--recordings", type=Path, help="Historical OrganizeIt recordings")
    p.add_argument("--frames", type=int, default=300)
    p.add_argument(
        "--task",
        choices=tomllib.loads((ROOT / "configs/organizeit_scoring.toml").read_text())["two_stage"],
        required=True,
    )
    a = p.parse_args()
    ep = None
    if a.recordings:
        ep = a.recordings / (a.recordings / (a.task + ".done")).read_text().strip()
    export(a.task, a.output / a.task, ep, a.frames, set_b=a.set_b)
