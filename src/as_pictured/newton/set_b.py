"""Verify each exported layout and the actual first physics sample before launch."""

import json

import numpy as np
from scipy.spatial.transform import Rotation

from ..sources.organizeit import SET_B_DIGEST, assets_for


def verify_poses(actual, expected, label):
    if actual.keys() != expected.keys():
        raise ValueError(f"{label}: mismatched object slots")
    for slot, ref in expected.items():
        row = np.asarray(actual[slot])
        if (not np.allclose(row[:3], ref[:3], atol=1e-6, rtol=0)
                or not np.isclose(abs(row[3:] @ ref[3:]), 1, atol=1e-6, rtol=0)
                or min(np.linalg.norm(row[3:] - ref[3:]), np.linalg.norm(row[3:] + ref[3:])) > 1e-5):
            raise ValueError(f"{label}: incorrect pose for {slot}")


def verify_export(directory, scene):
    if scene.get("set_b") != SET_B_DIGEST:
        raise ValueError("Use a fresh --set-b export for this run")
    for key, name in (("start", "messy"), ("goal", "tidy")):
        items = json.loads((directory / f"{name}.json").read_text())["items"]
        if scene["asset_ids"] != {i["slot"]: i["asset_id"] for i in items}:
            raise ValueError(f"{directory.name}: mismatched asset IDs")
        assets = assets_for(directory, items)
        expected = {}
        for item in items:
            pose = np.asarray(item["transform"])
            rot = pose[:3, :3] @ assets[item["asset_id"]]["stable_rotation"]
            expected[item["slot"]] = np.r_[pose[:3, 3], Rotation.from_matrix(rot).as_quat()]
        verify_poses(scene[key], expected, f"{directory.name}/{key}")
