"""Serial reconstruction never globally subtracts a physics pause from the agent."""
import json
import tempfile
import unittest
from pathlib import Path

from as_pictured.target import Protocol, extract, replay


class Replay(unittest.TestCase):
    def setUp(self):
        t = tempfile.TemporaryDirectory()
        self.addCleanup(t.cleanup)
        self.root = Path(t.name)
        trace = self.root/"trace"
        trace.mkdir()
        (self.root/"video").mkdir()
        (self.root/"video/frames.jsonl").write_text('{"mono_ns":0}')
        inv = dict(agent="example", task="demo", metadata=dict(gripper="test", physics_hz=250, time_limit_s=10))
        (trace/"invocation.json").write_text(json.dumps(inv))
        self.session = trace/"session.jsonl"
        rows = [
            ("agent.start", 0, {}), ("camera.pause", 1, {}),
            ("tool.begin", 3000, dict(id=2)), ("camera.resume", 3035, {}),
            ("motion.begin", 3036, dict(tick=5, data=dict(step=1, tool="gripper",
                                                        plan_start_ns=3035000000, points=[[0]]))),
            ("motion.end", 3100, dict(tick=15, data=dict(step=1, motion="completed"))),
            ("observation", 3300, dict(id=2, requested_ns=3100000000, copied_ns=3250000000, min_tick=15)),
            ("tool.end", 3301, dict(id=2)), ("agent.submitted", 3500, {})]
        self.session.write_text("".join(json.dumps(dict(event=k, mono_ns=t*10**6, **kw))+"\n"
                                        for k,t,kw in rows))

    def test_preserve_agent_cost_and_retime_camera(self):
        plan = extract(self.root)
        rows, summary = replay(plan, Protocol(image_ns=0))
        self.assertEqual(rows[0]["start_ns"], 3036000000)
        self.assertEqual(rows[0]["end_ns"], 3076000000)
        self.assertEqual(rows[1]["sample_ns"], 3100000000)
        self.assertEqual(summary["t_ns"], 3310000000)
        self.assertLess(summary["t_ns"]-summary["s_ns"], 4000000)
        for r in plan["tape"]:
            r["h_start_ns"] += 10**9
            r["h_end_ns"] *= 4
        self.assertEqual(replay(plan, Protocol(image_ns=0))[1], summary)

    def test_replay_preserves_pcm_setting(self):
        self.assertTrue(extract(self.root)["enable_pcm"])
        path = self.root / "trace/invocation.json"
        inv = json.loads(path.read_text())
        inv["metadata"]["contact_physics"] = dict(enable_pcm=False)
        path.write_text(json.dumps(inv))
        self.assertFalse(extract(self.root)["enable_pcm"])

    def test_deadline(self):
        plan = extract(self.root)
        for limit in (500, 3050000000, 3105000000, 3115000000):
            plan["limit_ns"] = limit
            rows, summary = replay(plan, Protocol())
            self.assertTrue(summary["timeout"])
            self.assertEqual(rows[-1]["end_ns"], limit)
            self.assertNotIn("frame", rows[-1])

    def test_invalid_dependency(self):
        self.session.write_text(self.session.read_text().replace('"min_tick": 15', '"min_tick": 16'))
        with self.assertRaisesRegex(ValueError, "dependency"):
            extract(self.root)
