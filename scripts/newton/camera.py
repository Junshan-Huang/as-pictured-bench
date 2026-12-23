"""Synchronous RGB readback with the original fixed camera and no frame reuse."""

import argparse
import time
from pathlib import Path

import numpy as np
import warp as wp
from newton.sensors import SensorCamera
from PIL import Image
from scipy.spatial.transform import Rotation
from world import World, xf


class Camera:
    def __init__(self, w, backend, samples):
        self.w = w
        self.backend = backend
        m = w.model
        m.bvh_build_shapes(w.state, backend=backend)
        c = self.camera = SensorCamera(m, backend=backend)
        c.create_default_light(direction=wp.vec3(0.0, 0.4472136, -0.8944272), color=(0.55, 0.55, 0.55))
        c.set_ambient_light((0.35, 0.35, 0.35), (0.19, 0.19, 0.19))
        cfg = c.default_render_config
        cfg.enable_textures = True
        cfg.enable_shadows = True
        cfg.enable_backface_culling = False
        if samples > 1:
            cfg.anti_aliasing = c.AntiAliasing.SSAA
        eye = np.array([0.0, -1.36, 2.64])
        z = eye - [0.0, 0.085, 1.09]
        z /= np.linalg.norm(z)
        x = np.array([1.0, 0.0, 0.0])
        q = Rotation.from_matrix(np.column_stack((x, np.cross(z, x), z))).as_quat()
        self.transform = wp.array([xf(np.r_[eye, q])], dtype=wp.transform, device=m.device)
        self.rays = c.compute_camera_rays_pinhole(960, 720, fov=0.62, sample_count=samples, device=m.device)
        self.image = c.allocate_image_color(1, 960, 720)

    def rgb(self):
        self.w.model.bvh_refit_shapes(self.w.state, backend=self.backend)
        self.camera.update(self.w.state, self.transform, self.rays, color_image=self.image)
        return self.image.numpy().view(np.uint8).reshape(720, 960, 4)[:, :, :3].copy()


class RTX:
    def __init__(self, w):
        from newton.viewer import ViewerRTX

        self.w = w

        class SensorViewer(ViewerRTX):
            def _add_camera_lights_and_render_product(self):
                super()._add_camera_lights_and_render_product()
                product = self.stage.GetPrimAtPath(self._render_product_path)
                product.GetAttribute("omni:rtx:dlss:frameGeneration").Set(False)

        v = self.viewer = SensorViewer(
            width=960, height=720, headless=True, async_rendering=False, environment="none"
        )
        v.set_model(w.model)
        from pxr import Gf, UsdLux

        dome = UsdLux.DomeLight.Define(v.stage, "/root/Softbox")
        dome.GetIntensityAttr().Set(360.0)
        light = UsdLux.DistantLight.Define(v.stage, "/root/Key")
        light.AddRotateXYZOp().Set(Gf.Vec3f(26.565, 0.0, 0.0))
        light.GetIntensityAttr().Set(700.0)
        light.GetAngleAttr().Set(4.0)
        v.camera.fov = float(np.degrees(0.62))
        v.set_camera(wp.vec3(0.0, -1.36, 2.64), pitch=float(np.degrees(np.arctan2(-1.55, 1.445))), yaw=90.0)
        self.frame = 0

    def rgb(self):
        v = self.viewer
        v.begin_frame(self.frame / 30)
        v.log_state(self.w.state)
        v.end_frame()
        self.frame += 1
        return v.get_frame().numpy().copy()


def benchmark(folder, backend, samples, out, repeat):
    out.mkdir(parents=True, exist_ok=True)
    t = time.perf_counter()
    w = World(folder)
    c = RTX(w) if backend == "rtx" else Camera(w, backend, samples)
    rgb = c.rgb()
    first = time.perf_counter() - t
    print("first", first, flush=True)
    if backend == "rtx":
        for _ in range(20):
            rgb = c.rgb()
    Image.fromarray(rgb).save(out / "start.png")
    w.place(w.meta["home"], w.meta["goal"])
    if backend == "rtx":
        for _ in range(20):
            c.rgb()
    Image.fromarray(c.rgb()).save(out / "goal.png")
    if not (folder / "motion.npz").exists():
        if backend == "rtx":
            c.viewer.close()
        return
    with np.load(folder / "motion.npz") as data:
        rows = [
            (q, {s: p for s, p in zip(w.slots, ps, strict=True)})
            for q, *ps in zip(data["q"], *[data[s] for s in w.slots], strict=True)
        ]

    def draw(row):
        w.place(*row)
        return c.rgb()

    for row in rows[:10]:
        draw(row)
    times = []
    for row in rows * repeat:
        t = time.perf_counter()
        rgb = draw(row)
        times.append((time.perf_counter() - t) * 1000)
    if backend == "rtx":
        c.viewer.close()
    Image.fromarray(rgb).save(out / "motion.png")
    np.savetxt(out / "ms.txt", times)
    (out / "setup_s.txt").write_text(str(first))
    print(
        folder.name,
        backend,
        samples if backend != "rtx" else "RealTimePathTracing",
        len(times),
        1000 / np.mean(times),
        np.percentile(times, [50, 95, 99]),
        max(times),
        flush=True,
    )


if __name__ == "__main__":
    a = argparse.ArgumentParser()
    a.add_argument("folder", type=Path)
    a.add_argument("output", type=Path)
    a.add_argument("--backend", choices=["warp", "optix", "rtx"], default="warp")
    a.add_argument("--samples", type=int, default=4)
    a.add_argument("--repeat", type=int, default=1)
    args = a.parse_args()
    if args.repeat < 1 or args.samples < 1:
        a.error("Samples and repetitions must be positive")
    benchmark(args.folder, args.backend, args.samples, args.output / args.folder.name, args.repeat)
