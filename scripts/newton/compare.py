"""Report frame deadlines and compare at-rest placements for the Set B replica."""

import csv
import json
import sys
import tomllib
from pathlib import Path

import numpy as np
from PIL import Image


def summarize(task, backend, ms):
    assert np.all(np.isfinite(ms)) and np.min(ms) > 0
    return [
        task,
        backend,
        len(ms),
        round(1000 / np.mean(ms), 2),
        *[round(t, 3) for t in np.percentile(ms, [50, 95, 99, 100])],
        int(np.sum(ms > 1000 / 30)),
    ]


def report(root, tasks):
    data = {"SAPIEN": [], "newton-rtx": [], "newton-warp": []}
    with (root / "camera.csv").open("w") as f:
        w = csv.writer(f)
        w.writerow(
            ["task", "backend", "frames", "fps", "p50_ms", "p95_ms", "p99_ms", "max_ms", "over_30fps_budget"]
        )
        for task in tasks:
            for backend, values in data.items():
                p = root / ("assets" if backend == "SAPIEN" else backend) / task
                prefix = "sapien_" if backend == "SAPIEN" else ""
                ms = np.loadtxt(p / (prefix + "ms.txt"))
                assert ms.ndim == 1 and len(ms) > 0
                if data["SAPIEN"]:
                    assert len(ms) == len(data["SAPIEN"][0])
                values.append(ms)
                w.writerow(summarize(task, backend, ms))
                a, b = [
                    np.array(Image.open(p / (prefix + s + ".png")).convert("RGB")) for s in ["start", "goal"]
                ]
                assert a.shape == b.shape == (720, 960, 3) and np.std(a) > 10 and np.std(b) > 10
                assert np.count_nonzero(a != b) > 10000
        for backend, values in data.items():
            w.writerow(summarize("all", backend, np.concatenate(values)))
    with (root / "rest.csv").open("w") as f:
        w = csv.writer(f)
        w.writerow(["task", "layout", "backend", "count", "placed", "max_mm", "max_deg"])
        for task in tasks:
            for which in ["start", "goal"]:
                before = None
                for backend in ["physx", "dynamics"]:
                    path = root / backend / (task + "_" + which)
                    rows = json.loads(path.with_suffix(".json").read_text())["objects"]
                    with np.load(path.with_suffix(".npz")) as file:
                        q = file["q"]
                        assert abs((len(q) - 1) * file["dt"] - 5) < 1e-6 and np.isfinite(q).all()
                        if before is not None:
                            np.testing.assert_allclose(before, q[0], atol=1e-5)
                        before = q[0]
                    w.writerow(
                        [
                            task,
                            which,
                            backend,
                            len(rows),
                            sum(x["placed_after"] for x in rows),
                            round(max(x["mm"] for x in rows), 4),
                            round(max(x["degrees"] for x in rows), 4),
                        ]
                    )


if __name__ == "__main__":
    policy = Path(__file__).resolve().parents[2] / "configs/organizeit_scoring.toml"
    report(Path(sys.argv[1]), tomllib.loads(policy.read_text())["two_stage"])
