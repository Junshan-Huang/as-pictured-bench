"""Render a private AsPictured host trace as a standalone HTML file and optional MP4."""
import argparse
import base64
import json
import math
import shutil
import subprocess
from bisect import bisect_right
from pathlib import Path

import pyarrow.parquet as pq

from as_pictured.host import export_host
from simple_rua.recording.trajectory import read_trajectory


def encoded(data):
    return base64.b64encode(data).decode("ascii")


def reports(trace):
    path = trace / "trajectory.parquet"
    if path.exists():
        for _, report in read_trajectory(path, reports_only=True):
            yield report
    else:
        with (trace / "metrics.jsonl").open() as stream:
            for line in stream:
                yield json.loads(line)


def request_labels(trace):
    path = trace / "model_requests.jsonl"
    labels = {}
    if path.is_file():
        with path.open() as stream:
            for row in map(json.loads, stream):
                if row["start_ns"] is None and "sampling_start" not in row["points"]:
                    continue
                usage = row["usage"]
                label = f"#{len(labels)+1} 入{usage.get('input_tokens', '?')} 出{usage.get('output_tokens', '?')}"
                # Older indices encoded the entire sampling span as model.request.
                timed = "status" in row and row["start_ns"] is not None
                labels[row["id"]] = ("model.request" if timed else "model.sampling", label)
    return labels


def timeline(run, path):
    table = pq.read_table(path)
    meta = table.schema.metadata
    inv = json.loads((run / "trace/invocation.json").read_text())
    zero = int(meta[b"origin_ns"])
    if meta[b"episode"].decode() != run.name or meta[b"format"] != b"simple-rua.host.v1":
        raise ValueError("Incompatible host index")
    frames = []
    with (run / "video/frames.jsonl").open() as src:
        for line, report in zip(src, reports(run / "trace"), strict=True):
            f = json.loads(line)
            if f["tick"] != report["tick"] or f["frame"] != len(frames):
                raise ValueError("Frame/score alignment error")
            metrics = report["metrics"]
            h = (f["published_ns"] - zero) / 1e9
            if (frames and frames[-1][0] > h) or (not frames and f["mono_ns"] != zero):
                raise ValueError("Inconsistent frame publication clock")
            frames.append([h, f["pts_us"], f["tick"], f["gap_mm"], f["source_frame"],
                           metrics["placed"], metrics["total"], metrics["mean_position_error_mm"],
                           metrics["mean_rotation_error_deg"]])
    labels = request_labels(run / "trace")
    events = []
    for r in table.to_pylist():
        if r["kind"] == "model.request" and r["native_id"] in labels:
            r["kind"], r["name"] = labels[r["native_id"]]
        elif r["kind"] == "model.sampling" and r["native_id"] in labels:
            r["name"] = labels[r["native_id"]][1]
        elif r["kind"].startswith("model.attempt_"):
            r["name"] = "#" + r["kind"].split("_")[-1]
            r["kind"] = "model.attempt"
        events.append([r[k] for k in ("start_ns", "end_ns", "kind", "name", "id", "tick", "frame",
                                      "step", "call", "outcome")])
    duration = max(max(b if b is not None else a for a, b, *_ in events) / 1e9, frames[-1][0])
    return dict(events=events, frames=frames, duration=duration, model=inv["model"],
                agent=inv["agent"], task=inv["task"], hz=inv["metadata"]["physics_hz"],
                full=bool(inv["metadata"].get("host_timing")), target="target_profile" in inv["metadata"])


def movie(run, dest, data, speed, fps, html, start, stop, window):
    import av
    import cv2
    from playwright.sync_api import sync_playwright

    times = [r[0] for r in data["frames"]]
    count = math.ceil((stop-start) * fps / speed) + 1
    cmd = ["ffmpeg", "-loglevel", "error", "-n", "-f", "image2pipe", "-framerate", str(fps),
           "-vcodec", "mjpeg", "-threads", "2", "-i", "-", "-an", "-pix_fmt", "yuv420p",
           "-c:v", "libx264", "-crf", "16", "-preset", "veryfast", "-threads", "4",
           "-movflags", "+faststart", str(dest)]
    with sync_playwright() as p, av.open(str(run / "video/scene.mp4")) as src:
        browser = p.chromium.launch(executable_path=shutil.which("google-chrome"), args=["--disable-gpu"])
        page = browser.new_page()
        page.goto(html.resolve().as_uri()+"#export")
        page.evaluate("ready")
        decoder = src.decode(video=0)
        current = -1
        with subprocess.Popen(cmd, stdin=subprocess.PIPE) as encoder:
            for n in range(count):
                h = min(start+n*speed/fps, stop)
                index = bisect_right(times, h)-1
                pixels = None
                while current < index:
                    frame = next(decoder)
                    current += 1
                    if frame.pts*frame.time_base*1000000 != data["frames"][current][1]:
                        raise ValueError(f"Unexpected PTS at frame {current}")
                    if current == index:
                        ok, jpg = cv2.imencode(".jpg", frame.to_ndarray(format="bgr24"),
                                               [cv2.IMWRITE_JPEG_QUALITY, 97])
                        if not ok:
                            raise ValueError("JPEG export failed")
                        pixels = encoded(jpg)
                result = page.evaluate("a => capture(...a)", [h, index, pixels, speed, window])
                encoder.stdin.write(base64.b64decode(result))
                if n % 120 == 0:
                    print(f"{n}/{count}  H={h:.3f} s", flush=True)
            encoder.stdin.close()
            if encoder.wait():
                raise RuntimeError("ffmpeg failed")
        browser.close()


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("run", type=Path)
    cli.add_argument("prefix", type=Path)
    cli.add_argument("--index", type=Path)
    cli.add_argument("--speed", type=float, help="Also export MP4 at this speed")
    cli.add_argument("--fps", type=int, default=24)
    cli.add_argument("--start", type=float, default=0)
    cli.add_argument("--stop", type=float)
    cli.add_argument("--window", type=float, help="Seconds across the video ruler")
    args = cli.parse_args()
    if args.fps <= 0 or (args.speed is not None and not 0 < args.speed < math.inf):
        cli.error("Speed and FPS must be positive")
    run, base = args.run, args.prefix
    path = args.index or run / "trace/host_events.parquet"
    if not path.exists() and not args.index:
        path = export_host(run, base.with_suffix(".parquet"))
    data = timeline(run, path)
    stop = data["duration"] if args.stop is None else args.stop
    if not 0 <= args.start < stop <= data["duration"] or (args.window is not None and args.window <= 0):
        cli.error("Invalid H interval or window")
    html = base.with_suffix(".html")
    template = Path(__file__).with_name("viewer.html").read_text()
    with html.open("w") as stream:
        stream.write(template.replace("__TRACE__", json.dumps(data, separators=(",", ":")).replace("<", r"\u003c"))
                     .replace("__GOAL__", encoded((run/"obs/goal.png").read_bytes()))
                     .replace("__MOVIE__", encoded((run/"video/scene.mp4").read_bytes())))
    if args.speed:
        movie(run, base.with_suffix(".mp4"), data, args.speed, args.fps, html, args.start, stop, args.window)


if __name__ == "__main__":
    main()
