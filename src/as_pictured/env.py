"""SimpleRUA Panda with private pose traces and a task deadline."""
import json
import time
from types import SimpleNamespace

import numpy as np
import sapien
from simple_rua.environment import Evaluation
from simple_rua_envs.organize_it import OrganizeIt, spawn as spawn_mesh, table_material
from simple_rua_envs.panda.robot import CAMERA_HZ, DEFAULT_GRIPPER, GRIPPERS, PHYSICS_HZ
from simple_rua_envs.panda.scene import SceneObject, create_scene, create_table

from .calibration import add_calibration
from .scoring import Scorer
from .sources.organizeit import BASE_SIDE_MM, OrganizeItSource, asset_root, assets_for


def spawn(scene, directory, asset, slot):
    """Resolve single-body URDFs and respect OrganizeIt's separate collision overrides."""
    visual, collision = asset["visual"], asset["collision"]
    if visual.suffix != ".urdf":
        obj = spawn_mesh(scene, directory, asset, slot)
    else:
        scale, phys = asset["scale"], asset["physics"]
        if len(set(scale)) != 1:
            raise ValueError(f"Expected uniform URDF scale for {visual}")
        loader = scene.create_urdf_loader()
        loader.scale = scale[0]
        loader.fix_root_link = False
        loader.load_multiple_collisions_from_file = True
        articulations, actors, _ = loader.parse(str(visual))
        if articulations or len(actors) != 1:
            raise ValueError(f"Expected one rigid body in {visual}")
        builder = actors[0]
        builder._auto_inertial = True  # Recompute from the actual collision geometry.
        builder.set_physx_body_type("dynamic")
        material = sapien.physx.PhysxMaterial(phys["friction"], phys["friction"], phys["restitution"])
        if collision == visual:
            for record in builder.collision_records:
                record.material = material
        else:
            builder.collision_records.clear()
            builder.add_multiple_convex_collisions_from_file(filename=str(collision), scale=scale, material=material)
        entity = builder.build(name=slot)
        body = entity.find_component_by_type(sapien.physx.PhysxRigidDynamicComponent)
        inertia = body.inertia.astype(float) * (phys["mass"] / body.mass)
        body.set_mass(phys["mass"])
        body.set_inertia(inertia)
        body.set_max_depenetration_velocity(.5)
        stable = np.eye(4)
        stable[:3, :3] = asset["stable_rotation"]
        obj = SceneObject(entity, sapien.Pose(stable))
    body = obj.entity.find_component_by_type(sapien.physx.PhysxRigidDynamicComponent)
    render = obj.entity.find_component_by_type(sapien.render.RenderBodyComponent)
    if not body.collision_shapes or render is None or not render.render_shapes:
        raise ValueError(f"Missing collision or visual shapes for {slot} ({visual}, {collision})")
    return obj


def add_base(obj, side_mm):
    """Give a rounded convex hull a planar contact face at its existing lowest point."""
    body = obj.entity.find_component_by_type(sapien.physx.PhysxRigidDynamicComponent)
    obj.entity.set_pose(obj.stable)
    bottom = body.compute_global_aabb_tight()[0][2]
    half = side_mm / 2000
    material = body.collision_shapes[0].physical_material
    # Two inscribed squares give a round foot eight evenly spaced support corners.
    # spawn() has already set mass and inertia explicitly. The base is collision-only.
    for yaw in (0, np.pi / 4):
        base = sapien.physx.PhysxCollisionShapeBox([half, half, .001], material)
        rotation = [np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)]
        base.local_pose = obj.stable.inv() * sapien.Pose([0, 0, bottom + .001], rotation)
        body.attach(base)


class AsPictured(OrganizeIt):
    instruction = ("Rearrange the objects on the table to match the goal image, including orientations. "
                   "The camera is fixed. Time is running while you think. Release the objects, open "
                   "the gripper fully, leave the arm still for at least one second and exit when done.")

    @staticmethod
    def load(directory, *, enable_pcm=False):
        start = json.loads((directory / "messy.json").read_text())
        assets = assets_for(directory, start["items"])
        # PCM is a scene creation flag. Keep this choice local to AsPictured.
        defaults = sapien.physx.get_scene_config()
        config = sapien.physx.get_scene_config()
        config.enable_pcm = enable_pcm
        sapien.physx.set_scene_config(config)
        try:
            scene = create_scene(PHYSICS_HZ)
        finally:
            sapien.physx.set_scene_config(defaults)
        if scene.physx_system.config.enable_pcm != enable_pcm:
            raise RuntimeError("PhysX did not apply the requested PCM setting")
        table = start["table"]
        texture = asset_root(directory) / "assets/textures/table" / start["table_texture"]
        material = table_material(texture, table["length"], table["width"])
        create_table(scene, **table, material=material)
        objects = {}
        for i in start["items"]:
            obj = spawn(scene, directory, assets[i["asset_id"]], i["slot"])
            if i["asset_id"] in BASE_SIDE_MM:
                add_base(obj, BASE_SIDE_MM[i["asset_id"]])
            obj.set_pose(sapien.Pose(np.array(i["transform"])))
            objects[i["slot"]] = obj
        return SimpleNamespace(scene=scene, objects=objects, table=table)

    def __init__(self, directory, gripper, *, camera_hz, time_limit_s):
        super().__init__(directory, gripper, camera_hz=camera_hz)
        add_calibration(self.spec.robot, self.camera, self.arm, self.scene.table)
        self.scorer = Scorer.from_task(directory, time_limit_s=time_limit_s, max_width=GRIPPERS[gripper])
        self.trace = None
        self.last_report = None
        self.spec.metadata.update(time_limit_s=self.scorer.limit, pose_trace_version=2, host_timing=2,
                                  revalidate_static_frames=True, joint_names=[j.name for j in self.arm.active_joints])
        self.spec.metadata["contact_physics"]["enable_pcm"] = self.scene.scene.physx_system.config.enable_pcm
        self.spec.metadata["contact_physics"]["base_support"] = dict(
            shape="two_squares_45deg", thickness_mm=2, side_mm=BASE_SIDE_MM)

    @staticmethod
    def trace_state(sample):
        q = sample["q"]
        if len(q) != 9:
            raise ValueError(f"Expected 7 Panda joints and 2 fingers at tick {sample['tick']}")
        return dict(sample["state"], joints=q[:7], finger_joints=q[7:])

    def evaluate(self, sample, seconds):
        r = self.scorer.update(sample["poses"], sample, seconds)
        times = sample.get("host")
        if times is not None:
            times["score_end_ns"] = time.monotonic_ns()
        self.last_report = r
        if self.trace is not None:
            # The public observation rounds joints and combines the two fingers.
            state = self.trace_state(sample)
            row = dict(tick=sample["tick"], seconds=seconds, step=sample["step"],
                       poses=sample["poses"], moving=sample["moving"], state=state)
            line = json.dumps(row, separators=(",", ":"), allow_nan=False) + "\n"
            if times is not None:
                times["pose_write_ns"] = time.monotonic_ns()
            self.trace.write(line)
            if times is not None:
                times["pose_end_ns"] = time.monotonic_ns()
        return Evaluation(success=r.success, metrics=r.metrics, terminated=r.timed_out,
                          reason="Time limit" if r.timed_out else None)


def make(task_id=None, *, gripper=DEFAULT_GRIPPER, camera_hz=CAMERA_HZ, time_limit_s=None, set_b=False):
    task = OrganizeItSource().task(task_id or "oi_0777", set_b=set_b)
    return AsPictured(task.directory, gripper, camera_hz=camera_hz, time_limit_s=time_limit_s)
