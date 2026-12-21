"""Loopback-only review server. Publish only named viewer files, never rollout directories."""
import argparse
import json
import mimetypes
import os
import shutil
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from threading import Lock
from urllib.parse import urlsplit

import numpy as np
from scipy.spatial.transform import Rotation

from as_pictured.sources.organizeit import SYMMETRIES
from as_pictured.symmetry import Symmetry

HERE = Path(__file__).resolve().parent
FREE_Z = {"axis": "z", "angle_deg": "free"}
VENDOR = ["build/three.module.min.js", "build/three.core.min.js",
          "examples/jsm/loaders/GLTFLoader.js", "examples/jsm/utils/BufferGeometryUtils.js"]


def evaluate(rules, preview=None):
    if not isinstance(rules, list) or len(rules) > 3:
        raise ValueError("最多支持三条旋转规则")
    axes = set()
    for r in rules:
        if (not isinstance(r, dict) or set(r) != {"axis", "angle_deg"} or
                r["axis"] not in ("x", "y", "z") or r["axis"] in axes or
                r["angle_deg"] not in (180, 120, 90, 60, "free")):
            raise ValueError("旋转轴或角度无效")
        axes.add(r["axis"])
    try:
        group = Symmetry(rules)
    except ValueError as exc:
        raise ValueError("组合无法在 720 个旋转内闭合，请调整角度") from exc
    if group.full:
        label = "全部三维朝向等价"
    elif group.axis is not None:
        axis = next(r["axis"] for r in rules if r["angle_deg"] == "free")
        label = f"绕 {axis.upper()} 轴自由旋转" + ("，允许首尾互换" if group.flip else "")
    else:
        n = len(group.inverse)
        label = "仅原始朝向" if n == 1 else f"{n} 种等价朝向（含原始）"
    result = dict(label=label, full=group.full)
    if preview is not None:
        axis, degrees = preview
        if axis not in ("x", "y", "z") or not 0 <= degrees <= 360:
            raise ValueError("预览角度无效")
        rel = Rotation.from_euler(axis, degrees, degrees=True).as_matrix()
        residual = group.residual(rel[None, :, :])[0]
        result["error"] = round(float(np.degrees(Rotation.from_matrix(residual).magnitude())), 5)
    return result


class Review:
    def __init__(self, folder):
        self.root = folder
        self.path = folder / "annotations.json"
        self.lock = Lock()
        self.catalog = json.loads((folder/"public/catalog.json").read_text())
        self.assets = {a["key"]: a for a in self.catalog["assets"]}
        if not self.assets or len(self.assets) != len(self.catalog["assets"]):
            raise ValueError("Expected unique asset IDs")
        for key, a in self.assets.items():
            a["initial"] = ([FREE_Z] if a["native_free"] else []) + SYMMETRIES.get(key, [])
            evaluate(a["initial"])
        self.state = dict(version=1, split=self.catalog["split"], keys=list(self.assets), reviews={})
        if self.path.exists():
            saved = json.loads(self.path.read_text())
            if saved != {**self.state, "reviews": saved["reviews"]} or not saved["reviews"].keys() <= self.assets.keys():
                raise ValueError("Review belongs to a different split or asset inventory")
            for row in saved["reviews"].values():
                evaluate(row["rules"])
            self.state = saved

    def save(self, data):
        key, rules, status, note = (data[k] for k in ("key", "rules", "status", "note"))
        if key not in self.assets or status not in ("later", "confirmed") or not isinstance(note, str) or len(note) > 500:
            raise ValueError("无效的资产、状态或备注")
        if evaluate(rules)["full"] and status == "confirmed" and data.get("accept_full") is not True:
            raise ValueError("请确认允许任意三维朝向")
        with self.lock:
            old = self.state["reviews"].get(key, {})
            revision = old.get("revision", 0)
            if data["revision"] != revision:
                raise FileExistsError("此资产已在其他页面更新，请刷新核对")
            row = dict(status=status, rules=rules, note=note.strip(), revision=revision+1)
            new = {**self.state, "reviews": {**self.state["reviews"], key: row}}
            tmp = self.path.with_suffix(".tmp")
            with tmp.open("w") as f:
                json.dump(new, f, ensure_ascii=False, indent=2)
                f.flush()
                os.fsync(f.fileno())
            tmp.replace(self.path)
            self.state = new
            return row

    def export(self):
        reviews = self.state["reviews"]
        lines = ["# Complete local symmetry groups. Empty lists require exact orientation.",
                 "[orientation_overrides]"]
        for key in self.assets:
            row = reviews.get(key)
            if not row or row["status"] != "confirmed":
                raise ValueError("请先确认全部资产，可随时下载 JSON 进度")
            rules = [f'{{ axis = "{r["axis"]}", angle_deg = {json.dumps(r["angle_deg"])} }}'
                     for r in row["rules"]]
            lines.append(f'{json.dumps(key, ensure_ascii=False)} = [{", ".join(rules)}]')
        return ("\n".join(lines)+"\n").encode()


def handler(db):
    public = db.root/"public"
    files = {"/": HERE/"index.html", "/app.js": HERE/"app.js", "/style.css": HERE/"style.css"}
    for name in VENDOR:
        files["/three/"+name] = db.root/"node_modules/three"/name
    for a in db.assets.values():
        files["/"+a["mesh"]] = public/a["mesh"]
        for ref in a["refs"]:
            name = ref["scene"]+".png"
            files["/"+name] = public/name
    for path in files.values():
        if not path.is_file():
            raise FileNotFoundError(path)

    class API(BaseHTTPRequestHandler):
        def send_data(self, obj, status=200, filename=None):
            raw = isinstance(obj, bytes)
            data = obj if raw else json.dumps(obj, ensure_ascii=False).encode()
            self.send_response(status)
            self.send_header("Content-Type", ("application/toml" if raw else "application/json")+"; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(data)))
            if filename:
                self.send_header("Content-Disposition", f'attachment; filename="{filename}"')
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            url = urlsplit(self.path).path
            if url == "/api/catalog":
                return self.send_data({**db.catalog, "reviews": db.state["reviews"]})
            if url == "/annotations.json":
                return self.send_data(db.state, filename="annotations.json")
            if url == "/orientations.toml":
                try:
                    return self.send_data(db.export(), filename="orientations.toml")
                except ValueError as exc:
                    return self.send_data(dict(error=str(exc)), 409)
            if url not in files:
                return self.send_error(404)
            path = files[url]
            self.send_response(200)
            self.send_header("Content-Type", mimetypes.guess_type(path)[0] or "application/octet-stream")
            self.send_header("Cache-Control", "no-store" if path.parent == HERE else "private, max-age=86400")
            self.send_header("Content-Length", str(path.stat().st_size))
            self.end_headers()
            with path.open("rb") as f:
                shutil.copyfileobj(f, self.wfile)

        def do_POST(self):
            if (self.headers.get_content_type() != "application/json" or
                    self.headers.get("Origin") != "http://"+self.headers.get("Host", "") or
                    urlsplit(self.headers.get("Origin", "")).hostname not in ("localhost", "127.0.0.1", "::1")):
                return self.send_error(403)
            try:
                length = int(self.headers.get("Content-Length", "0"))
                if not 0 < length < 8192:
                    return self.send_error(413)
                payload = json.loads(self.rfile.read(length))
                if self.path == "/api/save":
                    return self.send_data(db.save(payload))
                if self.path == "/api/check":
                    return self.send_data(evaluate(payload["rules"], payload["preview"]))
                self.send_error(404)
            except FileExistsError as exc:
                self.send_data(dict(error=str(exc)), 409)
            except (ValueError, KeyError, TypeError) as exc:
                self.send_data(dict(error=str(exc)), 400)
    return API


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("--port", default=8767, type=int)
    args = parser.parse_args()
    review = Review(args.folder.resolve())
    server = ThreadingHTTPServer(("127.0.0.1", args.port), handler(review))
    print(f"http://127.0.0.1:{args.port} · {len(review.assets)} assets · {review.path}", flush=True)
    server.serve_forever()
