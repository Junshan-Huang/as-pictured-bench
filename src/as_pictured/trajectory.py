"""Private Panda and dual YAM state columns and adapters for archived and live evaluation logs."""
import json
from math import isfinite

from simple_rua.recording.trajectory import read_trajectory, write_trajectory


def check_robot_frame(row, metric, frame, index, version=2):
    state = row["state"]
    if version == 3:
        q = state["q"]
        vectors = (q, state["joint_pos"], state["left"]["xyz"], state["left"]["quat_wxyz"],
                   state["right"]["xyz"], state["right"]["quat_wxyz"])
        if tuple(map(len, vectors)) != (16, 14, 3, 4, 3, 4):
            raise ValueError(f"Invalid YAM state at frame {index}")
        gaps = [-sum(q[i+6:i+8]) for i in (0, 8)]
        for i, gap in enumerate(gaps):
            arm = state["joint_pos"][7*i:7*i+7]
            if arm[:6] != q[8*i:8*i+6] or abs(arm[6] - min(1., max(0., gap / .0939))) > 1e-6:
                raise ValueError(f"Inconsistent YAM command layout at frame {index}")
        width = min(.0939, max(0., min(gaps)))
    else:
        vectors = (state["joints"], state["finger_joints"], state["xyz"], state["quat_wxyz"])
        if tuple(map(len, vectors)) != (7, 2, 3, 4):
            raise ValueError(f"Invalid robot state at frame {index}")
        width = sum(state["finger_joints"])
    if (not isfinite(state["width"]) or not all(isfinite(v) for vec in vectors for v in vec) or
            abs(width - state["width"]) > 5.1e-6 or
            round(state["width"] * 1000, 3) != frame["gap_mm"]):
        raise ValueError(f"Invalid robot state at frame {index}")
    if (frame["frame"] != index or frame["tick"] != row["tick"] or
            frame["pts_us"] / 1e6 != metric["task_s"] or
            row["step"] != metric["step"] or row["moving"] != metric["moving"]):
        raise ValueError(f"Video and trace disagree at frame {index}")


def _json_rows(trace):
    with (trace / "poses.jsonl").open() as poses, (trace / "metrics.jsonl").open() as reports:
        for pose, report in zip(poses, reports, strict=True):
            yield json.loads(pose), json.loads(report)


def _pose(index, record):
    if record["frame"] != index:
        raise ValueError(f"Trajectory out of order at frame {index}")
    state = record["state"]
    if "yaw_deg" in state and state["yaw_deg"] is None:
        del state["yaw_deg"]
    return dict(tick=record["tick"], seconds=record["task_ns"] / 1e9, step=record["step"],
                moving=record["moving"], poses=record["poses"], state=state)


def samples(run, version):
    """Read a complete archive or the original logs of an earlier run."""
    trace = run / "trace"
    if version == 1:
        yield from _json_rows(trace)
        return
    if version not in (2, 3):
        raise ValueError(f"Unknown pose trace version {version} in {run}")
    path = trace / "trajectory.parquet"
    if path.is_file():
        rows = ((_pose(i, r), m) for i, (r, m) in enumerate(read_trajectory(path)))
    else:
        rows = _json_rows(trace)
    with (run / "video/frames.jsonl").open() as frames:
        for index, ((row, metric), frame) in enumerate(zip(rows, frames, strict=True)):
            check_robot_frame(row, metric, json.loads(frame), index, version)
            yield row, metric


def _private_table(rows):
    import pyarrow as pa

    # SAPIEN exposes float32 poses and qpos. Rounded observations need float64.
    poses = pa.struct([(slot, pa.list_(pa.float32(), 7)) for slot in rows[0]["poses"]])
    if "joint_pos" in rows[0]["state"]:
        tcp = pa.struct([("xyz", pa.list_(pa.float64(), 3)), ("quat_wxyz", pa.list_(pa.float64(), 4))])
        fields = [("q", pa.list_(pa.float32(), 16)), ("joint_pos", pa.list_(pa.float64(), 14)),
                  ("left", tcp), ("right", tcp)]
    else:
        fields = [("joints", pa.list_(pa.float32(), 7)), ("finger_joints", pa.list_(pa.float32(), 2)),
                  ("xyz", pa.list_(pa.float64(), 3)), ("quat_wxyz", pa.list_(pa.float64(), 4)),
                  ("yaw_deg", pa.float64())]
    state = pa.struct(fields + [("width", pa.float64()), ("left_contact", pa.bool_()), ("right_contact", pa.bool_())])
    return pa.Table.from_pylist(rows, schema=pa.schema([
        ("tick", pa.int64()), ("poses", poses), ("state", state)]))


def archive(run, *, version=2):
    """Compact a completed episode after the recorder and replay have closed."""
    trace = run / "trace"
    rows = [row for row, _ in samples(run, version)]
    if not rows:
        raise ValueError(f"Empty pose trace in {run}")

    def verify(i, record):
        if _pose(i, record) != rows[i]:
            raise ValueError(f"Pose round trip failed at frame {i}")

    dest = write_trajectory(run, extra=_private_table(rows), verify=verify)
    (trace / "poses.jsonl").unlink()
    (trace / "metrics.jsonl").unlink()
    return dest
