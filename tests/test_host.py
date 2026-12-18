"""Sampled contact boundaries stay on the host clock, including camera pauses."""
import json
from pathlib import Path
import tempfile
import unittest

import pyarrow.parquet as pq

from as_pictured.host import export_host


class ContactTimeline(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.run = Path(temp.name)
        self.trace = self.run / "trace"
        self.trace.mkdir()
        (self.run / "video").mkdir()
        (self.trace / "invocation.json").write_text(json.dumps(dict(agent="scripted", metadata={})))
        (self.trace / "session.jsonl").write_text("")
        with (self.run / "video/frames.jsonl").open("w") as f:
            for i, h in enumerate([100, 133, 260, 293]):
                print(json.dumps(dict(frame=i, tick=8*i, mono_ns=h, wall_ns=h+1234,
                                      published_ns=h+10, paused_ns=94 if i>1 else 0)), file=f)
        self.rows = [dict(tick=8*i, state=dict(left_contact=l, right_contact=r))
                     for i, (l, r) in enumerate([(False,False),(True,False),(True,True),(True,True)])]

    def test_legacy_and_parquet(self):
        with (self.trace / "poses.jsonl").open("w") as f:
            for row in self.rows:
                print(json.dumps(row), file=f)
        legacy = pq.read_table(export_host(self.run, self.trace / "old.parquet"))
        import pyarrow as pa
        pq.write_table(pa.Table.from_pylist(self.rows), self.trace / "trajectory.parquet")
        new = pq.read_table(export_host(self.run))
        self.assertTrue(new.equals(legacy))
        self.assertEqual([(r["name"], r["start_ns"], r["end_ns"], r["frame"]) for r in new.to_pylist()
                          if r["kind"]=="contact"], [("L",33,160,1), ("LR",160,None,2)])

    def test_mismatch(self):
        (self.trace / "poses.jsonl").write_text(json.dumps(self.rows[1]))
        with self.assertRaisesRegex(ValueError, "misaligned"):
            export_host(self.run)
        self.assertFalse((self.trace / "host_events.parquet").exists())
