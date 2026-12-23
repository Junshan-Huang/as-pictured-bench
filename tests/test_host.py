"""Sampled contact boundaries stay on the host clock, including camera pauses."""
import json
from pathlib import Path
import tempfile
import unittest

import pyarrow.parquet as pq

from as_pictured.host import export_host
from scripts.timeline.export import request_labels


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

    def test_request_and_outer_sampling_are_distinct(self):
        with (self.trace / "poses.jsonl").open("w") as f:
            for row in self.rows:
                print(json.dumps(row), file=f)
        request = dict(id="r", start_ns=115, end_ns=151, status="completed",
                       points=dict(sampling_start=110, sampling_end=246),
                       usage=dict(input_tokens=19, output_tokens=4))
        legacy = dict(id="old", start_ns=101, end_ns=109, points={}, usage={})
        with (self.trace / "model_requests.jsonl").open("w") as f:
            for row in (legacy, request):
                print(json.dumps(row), file=f)
        self.assertEqual(request_labels(self.trace), {
            "old": ("model.sampling", "#1 入? 出?"), "r": ("model.request", "#2 入19 出4")})
        events = pq.read_table(export_host(self.run)).to_pylist()
        self.assertEqual({r["kind"]: (r["start_ns"], r["end_ns"], r["outcome"])
                          for r in events if r["native_id"] == "r"},
                         {"model.request": (15, 51, "completed"), "model.sampling": (10, 146, None)})

    def test_receipt_only_and_interrupted_sampling(self):
        with (self.trace / "poses.jsonl").open("w") as f:
            for row in self.rows:
                print(json.dumps(row), file=f)
        first = dict(id="one", start_ns=None, end_ns=None, status="completed",
                     points=dict(sampling_start=110, sampling_end=124, receipt=116, stop=124),
                     usage=dict(input_tokens=12, output_tokens=4))
        last = dict(id="two", start_ns=None, end_ns=None, status="partial",
                    points=dict(sampling_start=130), usage={})
        with (self.trace / "model_requests.jsonl").open("w") as f:
            for row in (first, last):
                print(json.dumps(row), file=f)
        labels = request_labels(self.trace)
        self.assertEqual(labels["one"], ("model.sampling", "#1 入12 出4"))
        self.assertEqual(labels["two"], ("model.sampling", "#2 入? 出?"))
        events = pq.read_table(export_host(self.run)).to_pylist()
        self.assertFalse(any(e["kind"] == "model.request" for e in events))
        self.assertEqual([(e["start_ns"], e["end_ns"]) for e in events if e["kind"] == "model.sampling"],
                         [(10, 24), (30, None)])

    def test_mismatch(self):
        (self.trace / "poses.jsonl").write_text(json.dumps(self.rows[1]))
        with self.assertRaisesRegex(ValueError, "misaligned"):
            export_host(self.run)
        self.assertFalse((self.trace / "host_events.parquet").exists())
