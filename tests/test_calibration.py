"""Compare the public Python helper with the renderer, independently of the agent."""
from itertools import product
import os
from types import SimpleNamespace
import unittest

import numpy as np

from as_pictured.calibration import add_calibration, camera_module


@unittest.skipUnless(os.environ.get("SIMPLE_RUA_GPU_TESTS") == "1", "requires SAPIEN")
class Calibration(unittest.TestCase):
    def test_table_frame_and_camera(self):
        from simple_rua_envs.panda.environment import robot_spec
        from simple_rua_envs.panda.robot import attach, PHYSICS_HZ
        from simple_rua_envs.panda.scene import create_scene

        table = dict(length=1.2, width=.7, height=.74, thickness=.05)
        scene = SimpleNamespace(scene=create_scene(PHYSICS_HZ), table=table)
        arm, camera = attach(scene, "linear140", camera=True)
        spec = robot_spec(arm, "linear140")
        add_calibration(spec, camera, arm, table)
        self.assertEqual(spec["arm_base"]["xyz_m"], [-.04, .49, 0])
        self.assertIn("SciPy", spec["python"]["runtime"])
        tcp = spec["gripper"]["tcp"]
        self.assertEqual(tcp["pad_face_size_m"], [.018, .018])
        self.assertEqual(tcp["table_touch_z_m"], .009)
        self.assertEqual(tcp["clearance_at_min_z_m"], .003)
        helper = {}
        exec(camera_module(spec["camera"]), helper)
        project, inverse = helper["project_xyz"], helper["pixel_to_xy"]
        K, E = camera.get_intrinsic_matrix(), camera.get_extrinsic_matrix()
        for x, y, z in product(np.linspace(-.6, .6, 7), np.linspace(-.35, .35, 5), [0, .05, .1, .2]):
            p = K @ (E[:3] @ [x, y, z + table["height"], 1])
            uv = p[:2] / p[2]
            np.testing.assert_allclose(project(x, y, z), uv, rtol=0, atol=.001)
            np.testing.assert_allclose(inverse(*uv, z), [x, y], rtol=0, atol=1e-6)
        with self.assertRaises(ValueError):
            project(*spec["camera"]["C"])
        with self.assertRaises(ValueError):
            inverse(480, 360, 2)
        with self.assertRaises(TypeError):
            inverse(480, 360)
