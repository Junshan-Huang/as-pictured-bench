"""OrganizeIt branch: 1,000 SAPIEN scenes, each a messy/tidy pair (CC BY 4.0).

Start = messy.json, goal = tidy.json (the human-authored tidy layout, rendered
from the same fixed camera by SimpleRUA). Splits live in splits/organizeit_*.txt.
"""
import csv
from hashlib import sha256
import json
import tomllib
from pathlib import Path

from .. import ROOT
from .base import Task

DATASET = ROOT / "data/raw/OrganizeIt-Dataset"   # TODO: read configs/paths.toml
SET_B = ROOT / "configs/organizeit_set_b"
SET_B_DIGEST = "d68b387f6970770bbc55aeb7240aa1b181d484d06fc8a642215c451dcfb6000a"
INDEX = DATASET / "metadata/scene_index.csv"
_ASSETS = tomllib.loads((ROOT / "configs/organizeit_assets.toml").read_text())
_SCORING = tomllib.loads((ROOT / "configs/organizeit_scoring.toml").read_text())
SYMMETRIES = _ASSETS["symmetries"]
HALF_YAW = {"axis": "z", "angle_deg": 180}
# Compatibility for older analysis scripts that only understand yaw periods.
YAW_PERIODS = {key: 180 for key, rules in SYMMETRIES.items() if rules == [HALF_YAW]}
BASE_SIDE_MM = _ASSETS["base_side_mm"]


def scoring_policy(task_id):
    if task_id not in _SCORING["two_stage"]:
        return dict(profile="v1")
    return dict(profile="two_stage", **_SCORING["pose"], containers=_SCORING["containers"].get(task_id, {}))


class OrganizeItSource:
    name = "organizeit"

    def __init__(self, dataset: Path = DATASET):
        self.dataset = dataset
        with (dataset / "metadata/scene_index.csv").open(encoding="utf-8-sig", newline="") as file:
            self.index = {r["id"]: r for r in csv.DictReader(file)}

    def task(self, task_id, *, set_b=False):
        row = self.index[task_id]
        layouts = self.dataset
        if set_b:
            manifest = (SET_B / "SHA256SUMS").read_bytes()
            if sha256(manifest).hexdigest() != SET_B_DIGEST:
                raise ValueError("Wrong Set B manifest")
            for line in manifest.decode().splitlines():
                digest, name = line.split()
                if sha256((SET_B / name).read_bytes()).hexdigest() != digest:
                    raise ValueError(f"Set B layout mismatch: {name}")
            if task_id not in (SET_B / "selected.txt").read_text().splitlines():
                raise ValueError(f"Not a Set B task: {task_id}")
            layouts = SET_B
        return Task(task_id, self.name, layouts / "organize_it_dataset" / task_id,
                    meta=dict(row, objects=int(row["objects"])))

    def tasks(self, split="organizeit_v1"):
        ids = (ROOT / "splits" / f"{split}.txt").read_text().split()
        return [self.task(i) for i in ids]


def asset_root(directory):
    return DATASET if directory.parents[1] == SET_B else directory.parents[1]


def assets_for(directory, items, *, symmetries=SYMMETRIES, yaw_periods=None):
    """Resolve native OrganizeIt meshes for SimpleRUA without the generation stack."""
    root = asset_root(directory) / "asset_library"
    sources = json.loads((root / "catalog.json").read_text())["source_roots"]
    index = {a["asset_id"]: root / a["asset_json"]
             for a in json.loads((root / "assets.json").read_text())["assets"]}
    result = {}
    for key in dict.fromkeys(item["asset_id"] for item in items):
        file = index[key]
        record = json.loads(file.read_text())
        bases = {"asset_dir": file.parent, "source_root": root / sources[record["source"]]}
        geom = record["geometry"]
        asset = dict(scale=geom["scale"], stable_rotation=geom["stable_rotation"],
                     physics=record["physics"], yaw_sensitive=record["semantics"]["yaw_sensitive"])
        if yaw_periods is None:
            asset["symmetries"] = symmetries.get(key, [])
        else:
            asset["yaw_period_deg"] = yaw_periods.get(key, 360)
        for kind in ("visual", "collision"):
            mesh = geom[kind + "_mesh"]
            asset[kind] = (bases[mesh["base"]] / mesh["path"]).resolve(strict=True)
        result[key] = asset
    return result
