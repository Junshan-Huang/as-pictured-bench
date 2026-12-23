import json
import os
from pathlib import Path
from unittest import TestCase, skipUnless

from as_pictured.newton.set_b import verify_export, verify_poses
from as_pictured.sources.organizeit import SET_B, OrganizeItSource


class TestSetB(TestCase):
    def test_legacy_and_wrong_pose_rejected(self):
        with self.assertRaisesRegex(ValueError, "fresh"):
            verify_export(None, {})
        expected = dict(phone=[1, 2, 3, 0, 0, 0, 1])
        verify_poses(dict(phone=[1, 2, 3, 0, 0, 0, -1]), expected, "start")
        with self.assertRaisesRegex(ValueError, "phone"):
            verify_poses(dict(phone=[1, 2, 3, 1, 0, 0, 0]), expected, "start")

    @skipUnless(os.getenv("ASP_NEWTON_SET_B"), "needs fresh --set-b exports")
    def test_reviewed_exports(self):
        root = Path(os.environ["ASP_NEWTON_SET_B"])
        source = OrganizeItSource()
        with self.assertRaisesRegex(ValueError, "Not a Set B task"):
            source.task("oi_0777", set_b=True)
        for task in (SET_B / "selected.txt").read_text().split():
            directory = source.task(task, set_b=True).directory
            self.assertNotEqual(directory, source.task(task).directory)
            scene = json.loads((root/task/"scene.json").read_text())
            verify_export(directory, scene)
            if task == "oi_0568":
                scene["goal"]["lamp-1-1"][0] += .125
                with self.assertRaisesRegex(ValueError, "lamp-1-1"):
                    verify_export(directory, scene)
            else:
                scene["start"] = scene["goal"]
                with self.assertRaisesRegex(ValueError, "incorrect pose"):
                    verify_export(directory, scene)
