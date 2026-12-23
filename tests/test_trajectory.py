import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import pyarrow.parquet as pq

from as_pictured.trajectory import archive, samples


class TrajectoryTests(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.run = Path(tmp.name)
        self.trace = self.run / "trace"
        self.trace.mkdir()
        (self.run / "video").mkdir()
        state = dict(joints=[.25]*7, finger_joints=[.03125, .015625], width=.04688,
                     xyz=[.21795, .1, .06], quat_wxyz=[1., 0., 0., 0.],
                     left_contact=True, right_contact=False)
        self.poses = []
        frames, metrics = [], []
        for i in range(3):
            time_ns = i*33333500
            pts = (time_ns+500)//1000
            frames.append(dict(frame=i, source_frame=i, rendered=True, pts_us=pts, wall_ns=100+i,
                               mono_ns=1000+time_ns, tick=i*8, paused_ns=0, gap_mm=46.88))
            report = dict(task="desk", tick=i*8, wall_ns=100+i, task_s=pts/1e6, paused_s=0.,
                          step=i, moving=False, success=i==1, terminated=i==2, reason="Time limit" if i==2 else None,
                          metrics=dict(placed=int(i==1), total=1, object_acc=float(i==1),
                                       mean_position_error_mm=abs(1-i)*40., mean_rotation_error_deg=0.))
            metrics.append(report)
            self.poses.append(dict(tick=i*8, seconds=time_ns/1e9, step=i, moving=False,
                                   state=dict(state, yaw_deg=12.) if i<2 else state,
                                   poses={"pen":[i*.25, 0., .75, 1., 0., 0., 0.]}))
        self.path = self.trace / "poses.jsonl"
        self.result = self.run / "result.json"
        self.result.write_text(json.dumps(dict(metrics[-1], status="environment_terminated")))
        for path, rows in [(self.path, self.poses), (self.trace/"metrics.jsonl", metrics),
                           (self.run/"video/frames.jsonl", frames)]:
            path.write_text("".join(json.dumps(r)+"\n" for r in rows))
        self.expected = list(samples(self.run, 2))

    def test_lossless_pose_and_evaluation(self):
        path = archive(self.run)
        self.assertEqual(list(self.trace.iterdir()), [path])
        self.assertEqual(list(samples(self.run, 2)), self.expected)
        tab = pq.read_table(path, columns=["tick", "metrics.placed", "state.joints", "success"])
        self.assertEqual(tab["placed"].to_pylist(), [0, 1, 0])
        self.assertEqual(tab["success"].to_pylist(), [False, True, False])
        self.assertEqual(tab["joints"][0].as_py(), [.25]*7)

    def test_yam_round_trip_checks_each_gripper(self):
        gap = .046875
        for row in self.poses:
            row["state"] = dict(
                q=[.25]*6 + [-gap/2]*2 + [-.25]*6 + [-gap]*2,
                joint_pos=[.25]*6 + [gap/.0939] + [-.25]*6 + [2*gap/.0939],
                left=dict(xyz=[-.25, 0., .1], quat_wxyz=[0., 1., 0., 0.]),
                right=dict(xyz=[.25, 0., .1], quat_wxyz=[0., 1., 0., 0.]),
                width=gap, left_contact=True, right_contact=False)
        video = self.run / "video/frames.jsonl"
        frames = [dict(json.loads(line), gap_mm=1000*gap) for line in video.read_text().splitlines()]
        video.write_text("".join(json.dumps(r)+"\n" for r in frames))
        self.path.write_text("".join(json.dumps(r)+"\n" for r in self.poses))
        expected = list(samples(self.run, 3))
        self.poses[-1]["state"]["joint_pos"][13] = 0.
        self.path.write_text("".join(json.dumps(r)+"\n" for r in self.poses))
        with self.assertRaisesRegex(ValueError, "Inconsistent YAM"):
            archive(self.run, version=3)
        self.path.write_text("".join(json.dumps(r)+"\n" for r, _ in expected))
        archive(self.run, version=3)
        self.assertEqual(list(samples(self.run, 3)), expected)

    def test_interrupted_run_retains_both_logs(self):
        self.result.write_text(json.dumps(dict(status="interrupted")))
        with self.assertRaisesRegex(ValueError, "interrupted"):
            archive(self.run)
        self.assertEqual(list(samples(self.run, 2)), self.expected)
        self.assertFalse((self.trace/"trajectory.parquet").exists())

    def test_failed_write_keeps_inputs(self):
        with patch.object(pq, "write_table", side_effect=OSError("write failed")):
            with self.assertRaisesRegex(OSError, "write failed"):
                archive(self.run)
        self.assertEqual(list(samples(self.run, 2)), self.expected)
        self.assertEqual(len(list(self.trace.iterdir())), 2)

    def test_precision_loss_aborts_before_cleanup(self):
        # An unexpected float64 joint must not be silently rounded to float32.
        self.poses[-1]["state"]["joints"][0] = .123456789123
        self.path.write_text("".join(json.dumps(r)+"\n" for r in self.poses))
        with self.assertRaisesRegex(ValueError, "Pose round trip"):
            archive(self.run)
        self.assertTrue(self.path.exists())
        self.assertTrue((self.trace/"metrics.jsonl").exists())
        self.assertEqual(len(list(self.trace.iterdir())), 2)
