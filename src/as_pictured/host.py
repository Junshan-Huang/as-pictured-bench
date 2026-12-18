"""Join private Panda contact samples to the generic host timeline."""
import json

import pyarrow.parquet as pq
from simple_rua.recording.host import write_host_events


def contacts(trace):
    path = trace / "trajectory.parquet"
    if path.exists():
        with pq.ParquetFile(path, page_checksum_verification=True) as data:
            columns = ["tick", "state.left_contact", "state.right_contact"]
            for batch in data.iter_batches(columns=columns, batch_size=2048):
                for row in batch.to_pylist():
                    yield dict(tick=row["tick"], **row["state"])
    else:
        with (trace / "poses.jsonl").open() as stream:
            for line in stream:
                row = json.loads(line)
                yield dict(tick=row["tick"], **row["state"])


def export_host(run, path=None):
    samples = iter(contacts(run / "trace"))
    previous = ""
    start = None

    def fingers(frame, emit):
        nonlocal previous, start
        state = next(samples, None)
        if state is None or frame["tick"] != state["tick"]:
            raise ValueError(f"Missing or misaligned contact sample at frame {frame['frame']}")
        current = ("L" if state["left_contact"] else "") + ("R" if state["right_contact"] else "")
        if current != previous:
            if previous:
                emit("contact", start["mono_ns"], frame["mono_ns"], name=previous,
                     tick=start["tick"], frame=start["frame"])
            previous, start = current, frame

    def finish(emit):
        if next(samples, None) is not None:
            raise ValueError("Extra contact samples")
        if previous:
            emit("contact", start["mono_ns"], None, name=previous,
                 tick=start["tick"], frame=start["frame"])

    return write_host_events(run, path, extra=fingers, finish=finish)
