"""Bake the benchmark's visual meshes into stable-frame GLBs for local review."""
import argparse
from collections import Counter
import json
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET

import numpy as np
import trimesh
import yaml

from as_pictured.sources.organizeit import OrganizeItSource, assets_for

LABELS = {
    "notebook": "笔记本", "clock": "闹钟", "calculator": "计算器", "pen": "笔",
    "mirror": "台镜", "perfume": "香水瓶", "skincare_bottle": "护肤瓶",
    "condiment_jar": "调味罐", "spice_shaker": "调料瓶", "seasoning_canister": "罐头",
    "sauce_bottle": "酱油瓶", "milktea": "饮料杯", "scissors": "剪刀", "tape": "胶带",
    "brushpen": "毛笔", "coaster": "杯垫", "teapot": "茶壶", "teecup": "茶杯",
    "bread": "面包", "plate": "盘子", "mug": "马克杯", "phone": "手机",
    "cereal_box": "麦片盒", "bowl": "碗", "milk": "牛奶盒", "pill_supplement_bottle": "保健品瓶",
    "cup": "杯子", "tv_remote": "遥控器", "kettle": "水壶",
}


def visual(asset):
    path = asset["visual"]
    scale = np.array(asset["scale"], dtype=float)
    if path.suffix == ".urdf":
        parts = ET.parse(path).findall(".//visual")
        if len(parts) != 1 or parts[0].find("origin") is not None:
            raise ValueError(f"Expected a single unshifted visual in {path}")
        mesh = parts[0].find("geometry/mesh")
        scale *= np.fromstring(mesh.attrib["scale"], sep=" ")
        path = path.parent / mesh.attrib["filename"]
    model = trimesh.load_scene(path, process=False)
    transform = np.eye(4)
    transform[:3, :3] = asset["stable_rotation"] @ np.diag(scale)
    model.apply_transform(transform)
    for geom in model.geometry.values():
        mat = geom.visual.material
        if hasattr(mat, "to_pbr"):
            mat = geom.visual.material = mat.to_pbr()
        # Keep labels and colour, with consistent diffuse lighting in the viewer.
        mat.normalTexture = mat.occlusionTexture = mat.metallicRoughnessTexture = None
        mat.metallicFactor, mat.roughnessFactor = 0, .72
        if mat.baseColorTexture is not None:
            mat.baseColorTexture.thumbnail((1024, 1024))
    return model


def prepare(out, split):
    out.mkdir(parents=True, exist_ok=True)
    scenes = {}
    items = []
    for task in OrganizeItSource().tasks(split):
        directory = task.directory
        layout = json.loads((directory / "tidy.json").read_text())
        scene = task.task_id
        items.extend(layout["items"])
        intr = yaml.safe_load((directory / "current_intrinsics.yaml").read_text())
        ext = yaml.safe_load((directory / "current_extrinsics.yaml").read_text())
        camera = np.array(ext["T_cam_from_world"])
        camera[:3, 3] -= camera[:3, 2] * layout["table"]["height"]
        scenes[scene] = (layout["items"], intr, camera)
        shutil.copyfile(directory / "reference_goal.png", out / f"{scene}.png")
    assets = assets_for(directory, items)
    catalog = []
    for index, (key, asset) in enumerate(assets.items()):
        model = visual(asset)
        filename = f"{index}.glb"
        model.export(out / filename)
        bounds = model.bounds
        if not np.allclose(trimesh.load_scene(out / filename, process=False).bounds, bounds, atol=1e-6):
            raise ValueError(f"GLB coordinate change for {key}")
        refs = []
        vertices = model.to_geometry().vertices
        for scene, (objects, intr, camera) in scenes.items():
            for obj in objects:
                if obj["asset_id"] != key:
                    continue
                xyz = trimesh.transform_points(vertices, camera @ obj["transform"])
                # SAPIEN camera convention is forward, left, up.
                uv = [intr["cx"], intr["cy"]] - xyz[:, 1:] / xyz[:, :1] * [intr["fx"], intr["fy"]]
                rect = np.array([uv.min(0), uv.max(0)]) / [intr["width"], intr["height"]]
                refs.append(dict(scene=scene, slot=obj["slot"], rect=rect.round(5).tolist()))
        role = refs[0]["slot"].rsplit("-", 2)[0]
        title = LABELS.get(role, key.split(":")[2])
        if "brush-pen" in key:
            title = "毛笔"
        elif "markpen" in key:
            title = "记号笔"
        elif role == "cutlery_b":
            title = {"spoon": "勺子", "fork": "叉子"}[key.split(":")[2]]
        catalog.append(dict(key=key, title=title, mesh=filename, refs=refs, bounds=bounds.tolist(),
                            native_free=not asset["yaw_sensitive"]))
        print(index + 1, title, key, len(refs), flush=True)
    counts = Counter(a["title"] for a in catalog)
    seen = Counter()
    for a in catalog:
        name = a["title"]
        if counts[name] > 1:
            seen[name] += 1
            a["title"] = f"{name} {seen[name]:02d}"
    (out / "catalog.json").write_text(json.dumps(dict(split=split, assets=catalog), ensure_ascii=False, indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--split", default="organizeit_candidate8")
    args = parser.parse_args()
    prepare(args.output, args.split)
