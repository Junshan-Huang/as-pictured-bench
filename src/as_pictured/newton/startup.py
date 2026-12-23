"""Unscored host-time events and optional camera warm-up for Newton."""

import argparse
import json
import os
from pathlib import Path
import time


def open_episode(task, assets, trace, *, set_b=False, yam=False):
    """Record phase boundaries immediately, including the wait before the first image."""
    with trace.open("x", buffering=1) as stream:
        def mark(phase, **fields):
            event = dict(phase=phase, mono_ns=time.monotonic_ns(), wall_ns=time.time_ns(), **fields)
            print(json.dumps(event), file=stream)
            return event["mono_ns"]

        base = Path(os.environ.get("XDG_CACHE_HOME", ""))
        if not base.is_absolute():
            base = Path.home() / ".cache"
        start = mark("import", task=task, pid=os.getpid(), ovrtx_cache_base=str(base / "ovrtx"),
                     warp_cache_override=os.environ.get("WARP_CACHE_PATH"))
        try:
            if yam:
                from .yam import YamEpisode as NewtonEpisode
            else:
                from .environment import NewtonEpisode
            episode = NewtonEpisode(task, assets, mark=mark, set_b=set_b)
        except Exception as exc:
            mark("error", exception=type(exc).__name__)
            raise
        end = mark("ready")
        backend = "YAM" if yam else "RTX"
        print(f"Newton + {backend} ready in {(end - start) / 1e9:.2f} s ({trace})", flush=True)
        return episode


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--task", required=True)
    parser.add_argument("--robot", choices=("panda", "yam"), default="panda")
    parser.add_argument("--set-b", action="store_true")
    parser.add_argument("--newton-assets", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True)
    env = open_episode(args.task, args.newton_assets, args.output / "newton_startup.jsonl",
                       set_b=args.set_b, yam=args.robot == "yam")
    try:
        from simple_rua.runner import save_images
        save_images(env.spec, args.output)
    finally:
        env.close()


if __name__ == "__main__":
    main()
