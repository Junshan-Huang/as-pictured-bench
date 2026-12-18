"""Retain original footage and actions, replacing the score overlay in a separate replay."""
import json
from pathlib import Path
import sys
import tempfile
from simple_rua.replay.export import export

run = Path(sys.argv[1]).resolve()
out = run / "rescored"
d = json.loads((run/"video/replay/index.json").read_text())
s = json.loads((out/"score.json").read_text())
d["evaluations"] = []
for sample in s["timeline"]:
    success = "t_stable_success" in sample
    metrics = dict(placed=sample["placed"], total=sample["total"])
    if success:
        metrics["time_s"] = round(sample["t_stable_success"], 2)
    d["evaluations"].append(dict(ms=round(sample["seconds"]*1000), success=success,
                                 metrics=metrics, reason="Rescored / yaw modulo 180 deg", terminated=success))
(out/"index.json").write_text(json.dumps(d))
with tempfile.TemporaryDirectory(dir=out) as tmp:
    export(run, Path(tmp), d)
    (Path(tmp)/"2x.mp4").replace(out/"2x.mp4")
