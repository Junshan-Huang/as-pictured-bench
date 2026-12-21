import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from as_pictured.scoring import Scorer, match_scores
from as_pictured.sources.organizeit import SYMMETRIES
from as_pictured.symmetry import Symmetry

PEN = "robotwin:glb:093_brush-pen:1"
ROLL = dict(axis="y", angle_deg="free")
FLIP = dict(axis="z", angle_deg=180)


def rotate(axis, degrees):
    return Rotation.from_euler(axis, degrees, degrees=True)


class TestSymmetry(unittest.TestCase):
    def setUp(self):
        self.goal = rotate("XYZ", [57, -21, 93])
        self.stable = rotate("x", 90)
        mat = np.eye(4)
        mat[:3, :3] = self.goal.as_matrix()
        self.items = [dict(slot="p", transform=mat, asset_id=PEN)]

    def scorer(self, rules):
        return Scorer(self.items, {PEN: dict(stable_rotation=self.stable.as_matrix(),
                                            yaw_sensitive=True, symmetries=rules)})

    def poses(self, relative, x=0.):
        q = (self.goal * relative * self.stable).as_quat()
        return {"p": [x, 0., 0., *np.roll(q, 1)]}

    def test_pen_roll_in_tilted_goal_preserves_tip_direction_and_position(self):
        s = self.scorer(SYMMETRIES[PEN])
        for angle in [0, 96.31, -22.5, 180]:
            pose = self.poses(rotate("y", angle))
            obj = s.compare(pose)["p"]
            self.assertTrue(obj["placed"])
            self.assertAlmostEqual(obj["rotation_error_deg"], 0, places=5)
            self.assertAlmostEqual(obj["angle_deg"], abs(angle), places=4)
            self.assertFalse(s.compare(self.poses(rotate("y", angle), x=.04))["p"]["placed"])
            reversed_tip = s.compare(self.poses(rotate("z", 180) * rotate("y", angle)))["p"]
            self.assertFalse(reversed_tip["placed"])
            self.assertAlmostEqual(reversed_tip["rotation_error_deg"], 180, places=5)

    def test_closure_includes_products_and_repeated_rotations(self):
        s = self.scorer([FLIP, dict(axis="x", angle_deg=180)])
        self.assertTrue(s.compare(self.poses(rotate("y", 180)))["p"]["placed"])
        self.assertFalse(s.compare(self.poses(rotate("y", 90)))["p"]["placed"])
        cube = Symmetry([dict(axis=k, angle_deg=90) for k in "xz"])
        self.assertEqual(len(cube.inverse), 24)
        residual = cube.residual(rotate("xyz", [[90, 90, 0], [0, 0, -90]]).as_matrix())
        np.testing.assert_allclose(residual, np.broadcast_to(np.eye(3), residual.shape), atol=1e-12)

    def test_roll_and_flip_share_one_nearest_target(self):
        s = self.scorer([ROLL, FLIP])
        for turn in [0, 180]:
            for roll in [43.271, 177, -95]:
                equiv = rotate("z", turn) * rotate("y", roll)
                obj = s.compare(self.poses(equiv * rotate("x", 18)))["p"]
                self.assertAlmostEqual(obj["rotation_error_deg"], 18)
                self.assertAlmostEqual(obj["tilt_deg"], 18)
                self.assertAlmostEqual(obj["yaw_deg"], 0)
                self.assertFalse(obj["placed"])
                self.assertTrue(s.compare(self.poses(equiv))["p"]["placed"])

    def test_free_oblique_axis_is_analytic(self):
        axis = np.array([1., 2., -3.])
        s = self.scorer([dict(axis=axis.tolist(), angle_deg="free")])
        axis /= np.linalg.norm(axis)
        for rel in Rotation.random(20, random_state=7):
            expected = np.degrees(np.arccos(axis @ rel.apply(axis)))
            self.assertAlmostEqual(s.compare(self.poses(rel))["p"]["rotation_error_deg"], expected)

    def test_two_free_axes_generate_all_rotations(self):
        for second in [dict(axis="x", angle_deg="free"), dict(axis="x", angle_deg=90)]:
            s = self.scorer([ROLL, second])
            self.assertTrue(s.compare(self.poses(rotate("xyz", [39, 112, 165])))["p"]["placed"])

    def test_roll_applies_to_matching_aps_and_settlement(self):
        right = self.items[0]["transform"].copy()
        right[0, 3] = .14
        self.items.append(dict(slot="p2", transform=right, asset_id=PEN))
        s = self.scorer([ROLL])
        start = {k: self.poses(rotate("z", 180))["p"] for k in ("p", "p2")}
        final = dict(p=self.poses(rotate("y", -170), .14)["p"], p2=self.poses(rotate("y", 90))["p"])
        self.assertEqual(s.compare(final)["p"]["target"], "p2")
        scores = match_scores([0, 1], [s.layout_quality(start), s.layout_quality(final)], 2)
        self.assertAlmostEqual(scores["final_match"], 100)
        self.assertAlmostEqual(scores["aps"], 75)
        frame = dict(moving=False, state=dict(width=.14, left_contact=False, right_contact=False))
        self.assertFalse(s.update(final, frame, 1.).success)
        self.assertTrue(s.update(final, frame, 2.).success)

    def test_bad_generators_fail_on_load(self):
        for rule in [{}, dict(axis="w", angle_deg=90), dict(axis=[0, 0, 0], angle_deg=180),
                     dict(axis="y", angle_deg=0), dict(axis="z", angle_deg=float("nan"))]:
            with self.subTest(rule=rule), self.assertRaises(ValueError):
                self.scorer([rule])
