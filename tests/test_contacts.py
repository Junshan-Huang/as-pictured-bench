"""Panda contact and object stability regressions without an agent."""
import os
import threading
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np


@unittest.skipUnless(os.environ.get("SIMPLE_RUA_GPU_TESTS") == "1", "requires SAPIEN and OrganizeIt assets")
class AssetBases(unittest.TestCase):
    def test_urdf_visual_and_collision_scale(self):
        import sapien
        from as_pictured.env import spawn
        from as_pictured.sources.organizeit import OrganizeItSource, assets_for
        from simple_rua_envs.panda.scene import create_scene

        scene = create_scene(250)
        for task, key, size_mm in [
            ("oi_0807", "robotwin:urdf:tape:003", [94, 94, 14]),
            ("oi_0160", "robotwin:urdf:plate:007", [158, 158, 16]),
        ]:
            with self.subTest(asset=key):
                directory = OrganizeItSource().task(task).directory
                asset = assets_for(directory, [{"asset_id": key}])[key]
                obj = spawn(scene, directory, asset, key)
                body = obj.entity.find_component_by_type(sapien.physx.PhysxRigidDynamicComponent)
                render = obj.entity.find_component_by_type(sapien.render.RenderBodyComponent)
                self.assertAlmostEqual(body.mass, asset["physics"]["mass"])
                self.assertGreater(len(body.collision_shapes), 1)
                for component in (body, render):
                    low, high = component.compute_global_aabb_tight()
                    np.testing.assert_allclose((high - low) * 1000, size_mm, atol=2)

    def test_base_handles_small_tilt_without_preventing_tipover(self):
        import sapien
        from as_pictured.env import AsPictured, add_base, spawn
        from as_pictured.sources.organizeit import BASE_SIDE_MM, OrganizeItSource, assets_for
        from simple_rua_envs.panda.robot import CONTACT_OFFSET_M, PHYSICS_HZ

        # Use the benchmark table and solver, independently of any particular split.
        directory = OrganizeItSource().task("oi_0610").directory
        env = AsPictured.load(directory)
        for obj in env.objects.values():
            env.scene.remove_entity(obj.entity)
        assets = assets_for(directory, [{"asset_id": key} for key in BASE_SIDE_MM])
        for key, side in BASE_SIDE_MM.items():
            obj = spawn(env.scene, directory, assets[key], key)
            with self.subTest(asset=key):
                body = obj.entity.find_component_by_type(sapien.physx.PhysxRigidDynamicComponent)
                mass, inertia, com = body.mass, body.inertia.copy(), body.cmass_local_pose
                add_base(obj, side)
                self.assertEqual(body.mass, mass)
                np.testing.assert_array_equal(body.inertia, inertia)
                np.testing.assert_array_equal(body.cmass_local_pose.p, com.p)
                for shape in body.collision_shapes:
                    shape.set_contact_offset(CONTACT_OFFSET_M)
                # The flat remote still rests on its back when released at 55 degrees.
                large_angle = 100 if key == "robotwin:glb:079_remotecontrol:6" else 55
                # The base of chip_can:007 loses support along the 285 degree axis.
                for angle, axis in ((5, 0), (5, 285), (large_angle, 0)):
                    a, d = np.radians([angle / 2, axis])
                    q = [np.cos(a), np.sin(a) * np.cos(d), np.sin(a) * np.sin(d), 0]
                    obj.set_pose(sapien.Pose(q=q))
                    z = env.table["height"] + .0005 - body.compute_global_aabb_tight()[0][2]
                    obj.entity.set_pose(sapien.Pose([0, 0, z], obj.entity.pose.q))
                    body.linear_velocity = body.angular_velocity = np.zeros(3)
                    body.wake_up()
                    for _ in range(8 * PHYSICS_HZ):
                        env.scene.step()
                    pose = obj.entity.pose * obj.stable.inv()
                    cosine = pose.to_transformation_matrix()[2, 2]
                    if angle == 5:
                        self.assertGreater(cosine, np.cos(np.radians(1)))
                        self.assertTrue(body.is_sleeping)
                    else:
                        self.assertLess(cosine, np.cos(np.radians(45)))
            env.scene.remove_entity(obj.entity)


@unittest.skipUnless(os.environ.get("SIMPLE_RUA_GPU_TESTS") == "1", "requires SAPIEN and desk assets")
class DeskContacts(unittest.TestCase):
    def setUp(self):
        from as_pictured.env import AsPictured
        from as_pictured.sources.organizeit import OrganizeItSource
        from simple_rua_envs.panda.physics import Physics

        scene = AsPictured.load(OrganizeItSource().task("oi_0610").directory)
        self.clock = scene.objects["clock-1-1"].entity
        self.z = self.clock.pose.p[2]
        self.contacts = set()
        self.retreats = []
        self.depth = 0.
        published = SimpleNamespace(value=-1)

        def receive(row):
            if not isinstance(row, dict) and row.kind == "motion.backtrack":
                self.retreats.append(row)
            if isinstance(row, dict):
                published.value = row["tick"]
            if isinstance(row, dict) or row.kind == "motion.backtrack":
                for pair in scene.scene.get_contacts():
                    names = {body.entity.name for body in pair.bodies}
                    if "clock-1-1" in names and "table" not in names:
                        for point in pair.points:
                            if point.impulse @ point.impulse > 1e-12:
                                self.contacts.update(names)
                                self.depth = max(self.depth, -point.separation)

        stop = threading.Event()
        self.physics = Physics(scene, "linear140", SimpleNamespace(send=receive), published, stop)
        worker = threading.Thread(target=self.physics.clock, args=(30,), daemon=True)
        worker.start()
        self.addCleanup(worker.join, 3)
        self.addCleanup(stop.set)

    def move(self, *points, tool="move_xyzyaw", stall=None):
        result = self.physics.drive(tool, dict(points=points))
        self.assertEqual(result.motion, "stalled" if stall else "completed")
        if stall:
            self.assertEqual(result.waypoint, stall)
            self.assertIn("50 N", result.detail)
            self.assertEqual(len(self.retreats), 1)
            event = self.retreats[0]
            self.assertEqual(event.data["waypoint"], stall)
            self.assertEqual(event.tick - event.data["source_tick"], 25)
            self.assertGreaterEqual(event.data["force_n"], 50)
            with self.physics.lock:
                # The servo uses a 0.01 rad end tolerance. Check the exact command separately.
                np.testing.assert_allclose(self.physics.arm.qpos[:7], event.data["target"], atol=.01)

    def height(self):
        with self.physics.lock:
            return self.clock.pose.p[2] - self.z

    def test_solver_settings(self):
        arm = self.physics.arm
        system = self.physics.env.scene.physx_system
        self.assertFalse(system.config.enable_tgs)
        self.assertFalse(system.config.enable_pcm)
        self.assertEqual(arm.solver_position_iterations, 255)
        self.assertAlmostEqual(system.timestep, .004)
        for body in [*arm.links, *system.rigid_dynamic_components]:
            for shape in body.collision_shapes:
                self.assertAlmostEqual(shape.contact_offset, .002)

    def test_exact_threshold_replays_measured_history_once(self):
        measured = []

        def load():
            measured.append(self.physics.arm.qpos[:7].copy())
            return 49.99 if len(measured) < 40 else 50.

        with patch.object(self.physics, "wrist_force", load):
            self.move([.14, .20, .25, 20], stall=1)
        self.assertEqual(len(measured), 40)
        np.testing.assert_allclose(self.retreats[0].data["target"], measured[14], atol=1e-7)

    def test_push_can_slide_clock(self):
        self.move([.005, .139, .26, 0], [.005, .139, .045, 0])
        self.move([.10, .139, .045, 0])
        with self.physics.lock:
            self.assertGreater(self.clock.pose.p[0], .20)
        self.assertFalse(self.retreats)

    def test_palm_press_does_not_embed_in_clock(self):
        self.move([.14, .20, .25, 20])
        self.move([.14, .20, .15, 20], [.14, .20, .07, 20], [.26, .20, .07, 20], stall=2)
        self.assertIn("panda_hand", self.contacts)
        self.assertLess(self.depth, .003)

    def check_wrist_rotation(self, yaw, quat, finger):
        self.move([.16, .30, .26, yaw], [.16, .30, .218, yaw])
        self.move([.16, .30, .218, *quat], tool="move_l", stall=1)
        self.assertIn(finger, self.contacts)
        self.move([.16, .30, .29, yaw])
        self.assertLess(self.depth, .003)
        self.assertAlmostEqual(self.height(), 0, delta=.002)

    def test_left_finger_does_not_hook_clock(self):
        self.check_wrist_rotation(15, [-.2588, .9659, 0, 0], "panda_leftfinger")

    def test_right_finger_does_not_hook_clock(self):
        # A local half turn swaps fingers while keeping the contact path fixed.
        self.check_wrist_rotation(-165, [0, 0, .9659, .2588], "panda_rightfinger")

    def test_grasp_carry_and_release(self):
        self.move([.164, .212, .32, -153], [.162, .212, .205, -153])
        self.move([.162, .212, .166, -153])
        self.physics.drive("gripper", dict(width=.035))
        self.move([.162, .212, .202, -153])
        self.move([.118, .18, .203, -78], [.076, .169, .202, 0])
        self.assertGreater(self.height(), .025)
        self.move([.079, .17, .168, 1.6])
        self.physics.drive("gripper", dict(width=.14))
        self.move([.079, .17, .29, 1.6])
        self.assertAlmostEqual(self.height(), 0, delta=.002)
        with self.physics.lock:
            self.assertAlmostEqual(self.clock.pose.p[0], .079, delta=.015)
