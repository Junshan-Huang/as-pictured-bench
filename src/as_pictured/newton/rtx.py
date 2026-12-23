"""Fixed ViewerRTX camera with base color, metallic, roughness and normal maps."""

from hashlib import sha256

import numpy as np
import warp as wp
from PIL import Image


def apply_maps(world, stage):
    from pxr import Gf, Sdf, UsdShade

    # Newton writes its own USD textures. Match decoded RGB instead of generated filenames.
    lookup = {}
    for key, body in world.meta["bodies"].items():
        with np.load(world.folder / (key + ".npz")) as arrays:
            for part in body["visual"]:
                if "texture" in part:
                    rgb = sha256(arrays[part["texture"]].tobytes()).digest()
                    if lookup.setdefault(rgb, part["maps"]) != part["maps"]:
                        raise ValueError(f"Ambiguous material on {key}")
    matched = set()
    types = Sdf.ValueTypeNames
    for prim in list(stage.Traverse()):
        if prim.GetName() != "PreviewSurface":
            continue
        surface = UsdShade.Shader(prim)
        source = surface.GetInput("diffuseColor").GetConnectedSource()
        if source is None:
            continue
        base = UsdShade.Shader(source[0].GetPrim())
        with Image.open(base.GetInput("file").Get().path) as im:
            key = sha256(im.convert("RGB").tobytes()).digest()
        maps = lookup[key]
        matched.add(key)
        base.GetInput("sourceColorSpace").Set("sRGB")
        packed = maps.get("roughness") == maps.get("metallic")
        textures = {}
        for kind, filename in maps.items():
            if filename not in textures:
                path = (world.folder / filename).resolve(strict=True)
                tex = UsdShade.Shader.Define(stage, prim.GetParent().GetPath().AppendChild(kind))
                tex.CreateIdAttr("UsdUVTexture")
                tex.CreateInput("file", types.Asset).Set(str(path))
                tex.CreateInput("sourceColorSpace", types.Token).Set("raw")
                tex.CreateInput("st", types.Float2).ConnectToSource(*base.GetInput("st").GetConnectedSource())
                textures[filename] = tex
            tex = textures[filename]
            if kind == "normal":
                tex.CreateInput("scale", types.Float4).Set(Gf.Vec4f(2, 2, 2, 1))
                tex.CreateInput("bias", types.Float4).Set(Gf.Vec4f(-1, -1, -1, 0))
                tex.CreateOutput("rgb", types.Float3)
                surface.CreateInput("normal", types.Normal3f).ConnectToSource(tex.ConnectableAPI(), "rgb")
            else:
                channel = {"roughness": "g", "metallic": "b"}[kind] if packed else "r"
                tex.CreateOutput(channel, types.Float)
                surface.GetInput(kind).ConnectToSource(tex.ConnectableAPI(), channel)
    if matched != lookup.keys():
        raise ValueError("ViewerRTX did not bind every exported material")


class RTX:
    def __init__(self, w, *, pbr=False, mark=lambda _: None):
        mark("viewer")
        from newton.viewer import ViewerRTX

        self.w = w

        class SensorViewer(ViewerRTX):
            def _init_ovrtx(self):
                mark("ovrtx_init")
                super()._init_ovrtx()
                mark("first_render")

            def _add_camera_lights_and_render_product(self):
                super()._add_camera_lights_and_render_product()
                product = self.stage.GetPrimAtPath(self._render_product_path)
                if pbr:
                    from pxr import Sdf
                    product.CreateAttribute("omni:rtx:post:tonemap:operator", Sdf.ValueTypeNames.Token).Set("none")
                product.GetAttribute("omni:rtx:dlss:frameGeneration").Set(False)

        v = self.viewer = SensorViewer(
            width=960, height=720, headless=True, async_rendering=False, environment="none"
        )
        mark("bind_model")
        v.set_model(w.model)
        mark("scene")
        from pxr import Gf, UsdLux

        dome = UsdLux.DomeLight.Define(v.stage, "/root/Softbox")
        dome.GetIntensityAttr().Set(565.0 if pbr else 360.0)
        light = UsdLux.DistantLight.Define(v.stage, "/root/Key")
        light.AddRotateXYZOp().Set(Gf.Vec3f(26.565, 0.0, 0.0))
        light.GetIntensityAttr().Set(130.0 if pbr else 700.0)
        light.GetAngleAttr().Set(4.0)
        v.camera.fov = float(np.degrees(0.62))
        v.set_camera(wp.vec3(0.0, -1.36, 2.64), pitch=float(np.degrees(np.arctan2(-1.55, 1.445))), yaw=90.0)
        self.frame = 0
        if pbr:
            for i, x in enumerate((-1, 1)):
                side = UsdLux.SphereLight.Define(v.stage, f"/root/Side{i}")
                side.AddTranslateOp().Set(Gf.Vec3d(x, 0, 1.8))
                side.GetIntensityAttr().Set(24500.)
                side.GetRadiusAttr().Set(.14)
            v.begin_frame(0.)
            v.log_state(w.state)
            mark("materials")
            apply_maps(w, v.stage)
            v.end_frame()
            self.frame = 1

    def close(self):
        if self.viewer is None:
            return
        import ovrtx

        # ViewerRTX uses OVRTX's default keep-alive. Clear it using the
        # documented temporary renderer so encoding does not hold driver
        # shader-cache locks or the shared graphics resources.
        self.viewer.close()
        self.viewer = None
        if self.frame:
            config = ovrtx.RendererConfig(keep_system_alive=False, log_level="error")
            ovrtx.Renderer(config=config).destroy()

    def rgb(self):
        v = self.viewer
        v.begin_frame(self.frame / 30)
        v.log_state(self.w.state)
        v.end_frame()
        self.frame += 1
        return v.get_frame().numpy().copy()
