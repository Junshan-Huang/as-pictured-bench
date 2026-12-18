"""Retain original footage and actions, replacing the score overlay in a separate replay."""
import json
from pathlib import Path
import sys
import tempfile
from simple_rua.replay.export import export

run = Path(sys.argv[1]).resolve()
out = Path(sys.argv[2]).resolve() if len(sys.argv) > 2 else run / "rescored"
d = json.loads((run/"video/replay/index.json").read_text())
s = json.loads((out/"score.json").read_text())
if s["scored_tick"] != d["result"]["tick"]:
    raise ValueError("Rescore must use the final recorded frame")
d["result"].update(metrics=s["metrics"], success=s["success"], reason=s["reason"])
d["evaluations"] = []
with (out/"progress.jsonl").open() as frames:
    previous = None
    for line in frames:
        frame = json.loads(line)
        last = frame["tick"] == s["scored_tick"]
        status = (frame["placed"], frame["success"])
        if status != previous or last:
            d["evaluations"].append(dict(ms=round(frame["seconds"]*1000), success=frame["success"],
                metrics=dict(placed=frame["placed"], total=frame["total"]),
                reason=s["reason"] if last else None, terminated=last and d["result"]["terminated"]))
        previous = status
if not previous or not last:
    raise ValueError("Missing final progress frame")
(out/"index.json").write_text(json.dumps(d))
with tempfile.TemporaryDirectory(dir=out) as tmp:
    export(run, Path(tmp), d)
    (Path(tmp)/"2x.mp4").replace(out/"2x.mp4")
