import json
import tempfile
import unittest
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from as_pictured.leaderboard import aggregate_errors, review_agent_errors
from as_pictured.scoring import Scorer
from as_pictured.sources.organizeit import YAW_PERIODS


def scorer(*, sensitive=True):
    rotation = Rotation.from_euler("x", 90, degrees=True).as_matrix()
    items = [dict(slot=k, asset_id="a", transform=np.eye(4)) for k in ("left", "right")]
    items[1]["transform"][0, 3] = .05
    return Scorer(items, {"a": dict(stable_rotation=rotation, yaw_sensitive=sensitive)}, time_limit_s=4)


def pose(x=0., z=0., yaw=0., tilt=0.):
    q = Rotation.from_euler("ZX", [yaw, 90+tilt], degrees=True).as_quat()
    return [x, 0., z, q[3], *q[:3]]


class TestScore(unittest.TestCase):
    def setUp(self):
        self.s = scorer()
        self.both = dict(left=pose(.05), right=pose())
        self.frame = dict(moving=False, state=dict(width=.14, left_contact=False, right_contact=False))

    def test_swap(self):
        result = self.s.compare(self.both)
        self.assertTrue(all(x["placed"] for x in result.values()))
        self.assertEqual(result["left"]["target"], "right")
        self.assertEqual(result["left"]["position_error_mm"], 0)

    def test_mean_errors_include_missed_objects(self):
        poses = dict(left=pose(-.03, z=.04, tilt=90, yaw=90), right=pose(.05))
        r = self.s.update(poses, self.frame, 4)
        self.assertTrue(r.timed_out)
        self.assertEqual(r.metrics["placed"], 1)
        self.assertAlmostEqual(r.objects["left"]["position_error_mm"], 50)
        self.assertAlmostEqual(r.objects["left"]["rotation_error_deg"], 120)
        self.assertAlmostEqual(r.metrics["mean_position_error_mm"], 25)
        self.assertAlmostEqual(r.metrics["mean_rotation_error_deg"], 60)

    def test_symmetric_rotation_keeps_tilt(self):
        poses = dict(left=pose(yaw=123, tilt=14), right=pose(.05))
        self.assertAlmostEqual(scorer(sensitive=False).compare(poses)["left"]["rotation_error_deg"], 14)
        goal = np.eye(4)
        goal[:3,:3] = Rotation.from_euler("x", 60, degrees=True).as_matrix()
        s = Scorer([dict(slot="a", asset_id="book", transform=goal)],
                   {"book":dict(stable_rotation=np.eye(3), yaw_sensitive=True, yaw_period_deg=180)})
        q = Rotation.from_euler("XZX", [60,180,14], degrees=True).as_quat()
        obj = s.compare({"a":[0,0,0,q[3],*q[:3]]})["a"]
        self.assertAlmostEqual(obj["rotation_error_deg"], 14)
        self.assertAlmostEqual(obj["raw_yaw_deg"], 180)

    def test_scene_and_object_weighting(self):
        rows = [dict(mean_position_error_mm=x, mean_rotation_error_deg=2*x) for x in [1,7]]
        objects = [dict(position_error_mm=x, rotation_error_deg=2*x) for x in [1,7,7]]
        result = aggregate_errors(rows, objects)
        self.assertEqual(result["mean_position_error_mm"], 4)
        self.assertEqual(result["mean_rotation_error_deg"], 8)
        self.assertEqual(result["object_weighted_mean_position_error_mm"], 5)
        self.assertEqual(result["object_weighted_mean_rotation_error_deg"], 10)

    def test_matching(self):
        poses = dict(left=pose(.022), right=pose(-.029))
        self.assertTrue(all(x["placed"] for x in self.s.compare(poses).values()))
        self.assertEqual(sum(x["placed"] for x in self.s.compare(dict.fromkeys(poses,pose())).values()),1)

    def test_position_only(self):
        poses = dict(left=pose(.022, yaw=90), right=pose(-.029))
        self.assertEqual(sum(o["placed"] for o in self.s.compare(poses).values()), 1)
        self.assertTrue(all(o["placed"] for o in self.s.compare(poses, position_only=True).values()))

    def test_errors(self):
        for p in [pose(-.031),pose(z=.021),pose(tilt=16),pose(yaw=-21),pose(tilt=180)]:
            self.assertFalse(self.s.compare(dict(left=p,right=pose(.05)))["left"]["placed"])
        self.assertTrue(self.s.compare(dict(left=pose(yaw=359),right=pose(.05)))["left"]["placed"])
        self.assertTrue(scorer(sensitive=False).compare(dict(left=pose(yaw=90),right=pose(.05)))["left"]["placed"])

    def test_perfume_half_turn_only(self):
        spec = dict(stable_rotation=Rotation.from_euler("x", 90, degrees=True).as_matrix(), yaw_sensitive=True)
        for i in (0,3):
            key = f"objaverse:glb:perfume:{i}"
            s = Scorer([dict(slot="bottle", asset_id=key, transform=np.eye(4))], {key:dict(spec, yaw_period_deg=YAW_PERIODS.get(key,360))})
            self.assertEqual(s.compare({"bottle":pose(yaw=178.9)})["bottle"]["placed"], i == 0)
            self.assertFalse(s.compare({"bottle":pose(yaw=90)})["bottle"]["placed"])
            self.assertFalse(s.compare({"bottle":pose(tilt=90,yaw=180)})["bottle"]["placed"])

    def test_notebook_half_turn_only(self):
        key = "robotwin:glb:092_notebook:1"
        spec = dict(stable_rotation=Rotation.from_euler("x", 90, degrees=True).as_matrix(), yaw_sensitive=True)
        for asset in (key, "robotwin:glb:092_notebook:2"):
            s = Scorer([dict(slot="book", asset_id=asset, transform=np.eye(4))], {asset:dict(spec, yaw_period_deg=YAW_PERIODS.get(asset,360))})
            for yaw in (0, 90, 161, 180, 199, 201, 270):
                r = s.compare({"book":pose(yaw=yaw)})["book"]
                self.assertEqual(r["placed"], yaw==0 or (asset==key and abs(yaw-180)<=20))
            self.assertFalse(s.compare({"book":pose(yaw=180,tilt=180)})["book"]["placed"])

    def test_hold_and_reset(self):
        def check(t, **change):
            return self.s.update(self.both, self.frame | change, t).success
        self.assertFalse(check(0))
        self.assertFalse(check(.8, moving=True))
        self.assertFalse(check(1))
        self.assertFalse(check(1.8, state=self.frame["state"] | {"width":.02}))
        self.assertFalse(check(2))
        self.assertFalse(check(2.5, state=self.frame["state"] | {"right_contact":True}))
        self.assertFalse(check(3))
        self.assertFalse(check(3.99))
        self.assertTrue(check(4))

    def test_timeout(self):
        self.s.update(self.both, self.frame, 3.1)
        r = self.s.update(self.both, self.frame, 4.2)
        self.assertTrue(r.timed_out)
        self.assertFalse(r.success)

    def test_bad_data(self):
        with self.assertRaises(ValueError):
            self.s.compare({})
        with self.assertRaises(ValueError):
            self.s.compare(self.both | {"left":pose(np.nan)})


class TestHarnessExit(unittest.TestCase):
    def test_dsh_flush_after_terminal_frame_only(self):
        with tempfile.TemporaryDirectory() as folder:
            run = Path(folder)
            (run / "trace").mkdir()
            (run / "trace/agent.jsonl").write_text(json.dumps(
                dict(event=dict(type="session", sessionId="session-a"))) + "\n")
            result = dict(status="environment_terminated", exit_code=0)
            frame = dict(wall_ns=100, terminated=True)
            fault = dict(event="agent.error", wall_ns=101, source="dsh",
                         info=dict(type="error", message='session "session-a": flush on a closed handle'))
            end = dict(event="agent.exit", wall_ns=105, status=result["status"], code=0)
            self.assertEqual(review_agent_errors(run, "dsh", result, frame, [end]), 0)
            self.assertEqual(review_agent_errors(run, "dsh", result, frame, [fault, end]), 1)
            for agent, status, last, events in [
                ("claude", result, frame, [fault, end]),
                ("dsh", dict(result, exit_code=1), frame, [fault, end]),
                ("dsh", result, dict(frame, terminated=False), [fault, end]),
                ("dsh", result, frame, [dict(fault, wall_ns=99), end]),
                ("dsh", result, frame, [dict(fault, wall_ns=100), end]),
                ("dsh", result, frame, [dict(fault, wall_ns=106), end]),
                ("dsh", result, frame, [dict(fault, info=dict(type="error", message="provider error")), end]),
                ("dsh", result, frame, [dict(fault, info=dict(type="error",
                 message='session "session-b": flush on a closed handle')), end]),
                ("dsh", result, frame, [fault, fault, end]),
            ]:
                with self.subTest(events=events), self.assertRaises(ValueError):
                    review_agent_errors(run, agent, status, last, events)

    def test_agy_interrupt_after_terminal_frame_only(self):
        with tempfile.TemporaryDirectory() as folder:
            run = Path(folder)
            (run / "trace").mkdir()
            (run / "trace/agent.jsonl").write_text(json.dumps(
                dict(event=dict(event="init", conversation_id="run-a"))) + "\n")
            result = dict(status="environment_terminated", exit_code=1)
            frame = dict(wall_ns=100, terminated=True)
            report = dict(conversation_id="run-a", status="ERROR", error="interrupted", finished_reason="interrupted")
            fault = dict(event="agent.error", wall_ns=101, source="agy", info=dict(event="result", result=report))
            end = dict(event="agent.exit", wall_ns=105, status=result["status"], code=1)
            self.assertEqual(review_agent_errors(run, "agy", result, frame, [fault, end]), 1)
            for change in [dict(conversation_id="run-b"), dict(status="SUCCESS"), dict(error="quota"),
                           dict(finished_reason="other")]:
                different = dict(fault, info=dict(event="result", result=report | change))
                with self.subTest(change=change), self.assertRaises(ValueError):
                    review_agent_errors(run, "agy", result, frame, [different, end])
            for events in [[dict(fault, wall_ns=100), end], [dict(fault, wall_ns=106), end],
                           [fault, dict(end, code=0)], [fault, fault, end], [dict(fault, source="dsh"), end]]:
                with self.subTest(events=events), self.assertRaises(ValueError):
                    review_agent_errors(run, "agy", result, frame, events)
