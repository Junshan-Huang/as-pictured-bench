from io import StringIO
import json
import os
import tempfile
import unittest
from dataclasses import asdict
from pathlib import Path
from unittest.mock import patch

import numpy as np
from scipy.spatial.transform import Rotation

from as_pictured.leaderboard import aggregate_errors, audit, review_agent_errors
from as_pictured.trajectory import check_robot_frame
from as_pictured.scoring import CONFIG, Scorer, match_scores
from as_pictured.sources.organizeit import SYMMETRIES, scoring_policy


def scorer(*, sensitive=True, policy=None):
    rotation = Rotation.from_euler("x", 90, degrees=True).as_matrix()
    items = [dict(slot=k, asset_id="a", transform=np.eye(4)) for k in ("left", "right")]
    items[1]["transform"][0, 3] = .05
    return Scorer(items, {"a": dict(stable_rotation=rotation, yaw_sensitive=sensitive)},
                  time_limit_s=4, policy=policy)


def pose(x=0., z=0., yaw=0., tilt=0.):
    q = Rotation.from_euler("ZX", [yaw, 90+tilt], degrees=True).as_quat()
    return [x, 0., z, q[3], *q[:3]]


class TestMatchScores(unittest.TestCase):
    def test_same_finish_at_different_times(self):
        for t, efficiency in [(300, 200/3), (600, 100/3)]:
            scores = match_scores([0, t], [.25, 1], 900)
            self.assertEqual(scores["final_match"], 100)
            self.assertAlmostEqual(scores["efficiency_score"], efficiency)
            self.assertAlmostEqual(scores["aps"], (100 + efficiency) / 2)

    def test_partial_exit_and_regression(self):
        # Zero, then 100 for 1 s, zero for 2 s, then 50 for the remaining 6 s.
        self.assertEqual(match_scores([0, 1, 2, 4], [.5, 1, .25, .75], 10),
                         dict(final_match=50, efficiency_score=40, aps=45))

    def test_deadline_clips_last_interval(self):
        self.assertEqual(match_scores([0, 2, 4.001], [0, .5, 1], 4),
                         dict(final_match=100, efficiency_score=25, aps=62.5))

    def test_bad_inputs(self):
        for t, q in [([], []), ([1], [0]), ([0], [1]), ([0], [np.nan]), ([0, 1], [0]),
                     ([0, 0], [0, 1]), ([0, 4, 5], [0, .5, 1])]:
            with self.assertRaises(ValueError):
                match_scores(t, q, 4)


class TestTwoStage(unittest.TestCase):
    def setUp(self):
        self.policy = scoring_policy("oi_0326")
        self.s = scorer(policy=self.policy)

    def test_gates_use_full_distance_and_symmetry_adjusted_rotation(self):
        for p in [pose(-.030), pose(z=.030), pose(-.024, z=.019), pose(yaw=20),
                  pose(tilt=20), pose(tilt=14, yaw=16), pose(tilt=180), pose(-.04, yaw=90)]:
            with self.subTest(p=p):
                poses = dict(left=p, right=pose(.05))
                item = self.s.compare(poses)["left"]
                self.assertFalse(item["placed"])
                self.assertEqual(item["score"], 0)
                self.assertAlmostEqual(self.s.layout_quality(poses), .5)
        poses = dict(left=pose(yaw=180), right=pose(.05))
        self.assertTrue(self.s.compare(poses, position_only=True)["left"]["placed"])
        self.assertAlmostEqual(scorer(sensitive=False, policy=self.policy).layout_quality(poses), 1)
        self.assertEqual(scoring_policy("oi_0610"), {"profile": "v1"})
        self.assertGreater(scorer().layout_quality(poses), .75)

    def test_precision_has_no_floor_and_includes_every_object(self):
        for p, score in [(pose(), 100), (pose(-.015), 75), (pose(yaw=10), 75),
                         (pose(-.015, yaw=10), 56.25), (pose(tilt=19), 9.75),
                         (pose(z=.02999), 100 * (1 - (29.99/30)**2))]:
            with self.subTest(score=score):
                poses = dict(left=pose(.05), right=p)
                obj = self.s.compare(poses)["right"]
                self.assertTrue(obj["placed"])
                self.assertEqual(obj["target"], "left")
                self.assertAlmostEqual(obj["score"], score)
                self.assertAlmostEqual(self.s.layout_quality(poses), (100 + score) / 200)

    def test_container_is_relative_to_upright_container_and_target_slot(self):
        items = [dict(slot=k, asset_id=a, transform=np.eye(4)) for k, a in
                 [("vessel", "v"), ("inside", "a"), ("desk", "a")]]
        items[2]["transform"][0, 3] = .4
        assets = {a: dict(stable_rotation=Rotation.from_euler("x", 90, degrees=True).as_matrix(),
                          yaw_sensitive=True) for a in ("a", "v")}
        rule = dict(container="vessel", axis_mm=[[0, 0, 0], [0, 0, 150]],
                    rim_mm=110, radius_mm=35, min_depth_mm=30)
        s = Scorer(items, assets, policy=dict(self.policy, containers={"inside": rule}))
        # Identical items can exchange roles. The vessel itself is off target.
        p = dict(vessel=pose(.1), inside=pose(.4), desk=pose(.11, z=.005, yaw=95))
        obj = s.compare(p)
        self.assertEqual(obj["desk"]["target"], "inside")
        self.assertEqual(obj["desk"]["rule"], "container")
        self.assertEqual(obj["inside"]["rule"], "pose")
        self.assertEqual(obj["vessel"]["score"], 0)
        self.assertEqual(obj["desk"]["score"], 100)
        self.assertAlmostEqual(s.layout_quality(p), 2/3)
        # Outside, just touching the rim, through the bottom, across the rim, through a wall.
        for invalid in [pose(.15), pose(.1, z=.109), pose(.1, z=-.01),
                        pose(.1, z=.11, tilt=90), pose(.1, z=.005, tilt=35)]:
            q = p | {"desk": invalid}
            self.assertFalse(s.compare(q)["desk"]["placed"])
            self.assertAlmostEqual(s.layout_quality(q), 1/3)
        # Even a fully inserted object fails if the vessel is tipped over.
        tipped = p | dict(vessel=pose(.1, tilt=90), desk=pose(.1, tilt=90))
        obj = s.compare(tipped)["desk"]
        self.assertTrue(obj["inside"])
        self.assertFalse(obj["container_upright"])
        self.assertEqual(obj["score"], 0)

    def test_invalid_policy_fails_at_load(self):
        for change in [dict(profile="unknown"), dict(rotation_deg=0), dict(position_mm=-1),
                       dict(containers={"left": dict(container="right", axis_mm=[[0, 0, 0]],
                                                      rim_mm=15, radius_mm=3, min_depth_mm=5)})]:
            with self.assertRaises(ValueError):
                scorer(policy=dict(self.policy, **change))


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
            s = Scorer([dict(slot="bottle", asset_id=key, transform=np.eye(4))], {key:dict(spec, symmetries=SYMMETRIES[key])})
            self.assertTrue(s.compare({"bottle":pose(yaw=178.9)})["bottle"]["placed"])
            self.assertFalse(s.compare({"bottle":pose(yaw=90)})["bottle"]["placed"])
            self.assertFalse(s.compare({"bottle":pose(tilt=90,yaw=180)})["bottle"]["placed"])

    def test_notebook_requires_correct_direction(self):
        key = "robotwin:glb:092_notebook:1"
        spec = dict(stable_rotation=Rotation.from_euler("x", 90, degrees=True).as_matrix(), yaw_sensitive=True)
        for asset in (key, "robotwin:glb:092_notebook:2"):
            s = Scorer([dict(slot="book", asset_id=asset, transform=np.eye(4))], {asset:dict(spec, symmetries=SYMMETRIES.get(asset, []))})
            for yaw in (0, 90, 161, 180, 199, 201, 270):
                r = s.compare({"book":pose(yaw=yaw)})["book"]
                self.assertEqual(r["placed"], yaw == 0)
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

    def test_stable_success_does_not_disable_the_deadline(self):
        self.s.update(self.both, self.frame, 0.)
        stable = self.s.update(self.both, self.frame, 1.)
        self.assertTrue(stable.success)
        self.assertFalse(stable.timed_out)
        self.assertNotIn("t_stable_success", stable.metrics)
        last = self.s.update(self.both, self.frame, 4.)
        self.assertTrue(last.success)
        self.assertTrue(last.timed_out)

    @unittest.skipUnless(os.environ.get("SIMPLE_RUA_GPU_TESTS") == "1", "requires SAPIEN")
    def test_environment_requests_stop_only_at_deadline(self):
        from as_pictured.env import AsPictured

        env = AsPictured.__new__(AsPictured)
        env.scorer, env.trace = self.s, None
        sample = dict(self.frame, poses=self.both)
        env.evaluate(sample, 0.)
        stable = env.evaluate(sample, 1.)
        self.assertTrue(stable.success)
        self.assertFalse(stable.terminated)
        self.assertIsNone(stable.reason)
        moving = env.evaluate(dict(sample, moving=True), 2.)
        self.assertFalse(moving.success)
        self.assertFalse(moving.terminated)
        env.evaluate(sample, 3.)
        last = env.evaluate(sample, 4.)
        self.assertTrue(last.success)
        self.assertTrue(last.terminated)
        self.assertEqual(last.reason, "Time limit")

    @unittest.skipUnless(os.environ.get("SIMPLE_RUA_GPU_TESTS") == "1", "requires SAPIEN")
    def test_private_pose_trace_keeps_unrounded_joints_and_separate_fingers(self):
        from as_pictured.env import AsPictured

        env = AsPictured.__new__(AsPictured)
        env.scorer, env.trace = self.s, StringIO()
        q = np.array([.12345678] * 7 + [.025, .045], dtype=np.float32).tolist()
        state = dict(self.frame["state"], width=.07, joints=[.1234568]*7,
                     xyz=[.1, .2, .3], quat_wxyz=[1., 0., 0., 0.])
        sample = dict(tick=8, step=2, moving=True, state=state, poses=self.both, q=q)
        env.evaluate(sample, .0333334)
        row = json.loads(env.trace.getvalue())
        self.assertEqual(row["state"]["joints"] + row["state"]["finger_joints"], q)
        self.assertEqual(row["state"]["xyz"], state["xyz"])
        self.assertEqual(row["state"]["quat_wxyz"], state["quat_wxyz"])
        self.assertEqual(row["poses"], self.both)
        self.assertEqual((row["tick"], row["step"], row["moving"]), (8, 2, True))
        self.assertEqual(state["joints"], [.1234568]*7)
        self.assertNotIn("finger_joints", state)

    def test_robot_frame_matches_video_and_progress(self):
        state = dict(self.frame["state"], joints=[.1]*7, finger_joints=[.07, .07],
                     xyz=[0., 0., .1], quat_wxyz=[1., 0., 0., 0.])
        row = dict(state=state, tick=8, step=1, moving=True)
        metric = dict(step=1, moving=True, task_s=.033333)
        frame = dict(frame=1, tick=8, pts_us=33333, gap_mm=140.)
        check_robot_frame(row, metric, frame, 1)
        for change in (dict(frame=2), dict(tick=9), dict(pts_us=33334), dict(gap_mm=120.)):
            with self.assertRaises(ValueError):
                check_robot_frame(row, metric, frame | change, 1)
        for change in (dict(joints=[.1]*6), dict(finger_joints=[.07, .06]), dict(xyz=[0., 0., np.nan])):
            with self.assertRaises(ValueError):
                check_robot_frame(dict(row, state=state | change), metric, frame, 1)

    def test_audit_uses_final_frame_after_success_is_lost(self):
        # Perfect at 2 s. One item moves away before the agent exits at 3 s.
        misplaced = self.both | {"left": pose(.20)}
        poses, metrics = [], []
        for t, state in enumerate([misplaced, self.both, self.both, misplaced]):
            report = self.s.update(state, self.frame, t)
            poses.append(dict(tick=t, seconds=t, poses=state, **self.frame))
            metrics.append(dict(tick=t, task_s=t, paused_s=0., step=t, success=report.success,
                                terminated=report.timed_out, metrics=report.metrics))
        self.assertEqual([f["success"] for f in metrics], [False, False, True, False])
        with tempfile.TemporaryDirectory() as temp:
            run = Path(temp)
            trace = run / "trace"
            trace.mkdir()
            entry = dict(agent="scripted", model=None, effort=None, task="test")
            (run/"entry.json").write_text(json.dumps(dict(**entry, config=CONFIG, asset_symmetries={})))
            (run/"sandbox.json").write_text(json.dumps(dict(exit_code=0)))
            (run/"result.json").write_text(json.dumps(dict(**metrics[-1], task="test", status="finished", exit_code=0)))
            (run/"final.json").write_text(json.dumps(asdict(report)))
            (trace/"invocation.json").write_text(json.dumps(dict(**entry, metadata=dict(max_width=.14))))
            (trace/"session.jsonl").touch()
            for name, rows in [("poses", poses), ("metrics", metrics)]:
                (trace/f"{name}.jsonl").write_text("".join(json.dumps(row)+"\n" for row in rows))
            with patch("as_pictured.leaderboard.OrganizeItSource"), patch.object(
                    Scorer, "from_task", side_effect=[scorer(), scorer()]):
                row = audit(run)
        self.assertEqual((row["scored_tick"], row["task_s"], row["reason"]), (3, 3, "Agent exit"))
        self.assertEqual((row["peak"], row["placed"], row["success"], row["final_match"]), (2, 1, 0, 0))
        self.assertAlmostEqual(row["efficiency_score"], 50)
        self.assertAlmostEqual(row["aps"], 25)
        self.assertAlmostEqual(row["mean_position_error_mm"], 75)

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
