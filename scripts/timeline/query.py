"""Look up measured H intervals and their union in a half-open window (seconds)."""
import argparse
from decimal import Decimal
from pathlib import Path

from simple_rua.recording.host import query_host


def seconds(ns):
    return "open" if ns is None else f"{ns/1e9:.9f}"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("index", type=Path)
    parser.add_argument("start", type=Decimal)
    parser.add_argument("end", type=Decimal)
    parser.add_argument("kinds", nargs="*")
    args = parser.parse_args()
    a, b = (int(t * 10**9) for t in (args.start, args.end))
    events, covered = query_host(args.index, a, b, set(args.kinds) or None)
    print("    id     H start / s       H end / s   event")
    for e in events:
        info = " ".join(f"{k}={e[k]}" for k in
                        ("name", "tick", "frame", "step", "call", "native_id", "outcome")
                        if e[k] is not None)
        print(f"{e['id']:6} {seconds(e['start_ns']):>15} {seconds(e['end_ns']):>15}   {e['kind']} {info}")
    print(f"{len(events)} events   measured union {seconds(covered)} / {seconds(b-a)} s   "
          f"open ends {sum(e['end_ns'] is None for e in events)}")


if __name__ == "__main__":
    main()
