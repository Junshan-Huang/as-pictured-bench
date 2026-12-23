"""Three calibrated station views rendered together from one Newton state."""

import numpy as np
import warp as wp
from newton.sensors import SensorCamera
from scipy.spatial.transform import Rotation
from simple_rua_envs.yam import FORWARD, SIDES
from yam_arena import station

from .world import xf


class YamCamera:
    def __init__(self, world):
        self.world = w = world
        m = w.model
        m.bvh_build_shapes(w.state, backend="warp")
        camera = self.camera = SensorCamera(m, backend="warp")
        camera.create_default_light(direction=wp.vec3(.36, .3, -.88), color=(.63, .61, .59))
        camera.set_ambient_light((.42, .44, .47), (.23, .22, .22))
        cfg = camera.default_render_config
        cfg.enable_shadows = cfg.enable_textures = True
        cfg.enable_backface_culling = False
        rig = station.rig()
        top = rig.top_cam
        self.eye = FORWARD.apply(top.pos) + w.shift
        self.rotation = FORWARD * Rotation.from_quat(top.rot_xyzw)
        self.mounts = [rig.wrist_cams[s] for s in SIDES]
        self.hands = [w.links[s + "/gripper"] for s in SIDES]
        self.fixed = wp.array([xf(np.r_[self.eye, self.rotation.as_quat()])], dtype=wp.transform, device=m.device)
        self.wrists = wp.empty(2, dtype=wp.transform, device=m.device)
        self.world_ids = wp.zeros(2, dtype=wp.int32, device=m.device)

        def rays(lens, scale):
            return camera.compute_camera_rays_pinhole_opencv(
                lens.width * scale, lens.height * scale, lens.fx * scale, lens.fy * scale,
                lens.cx * scale, lens.cy * scale, device=m.device)

        self.overhead = rays(top.lens, 2)
        self.wrist = rays(self.mounts[0].lens, 1)
        self.top_rgb = camera.allocate_image_color(1, 1280, 720)
        self.hand_rgb = camera.allocate_image_color(2, 640, 360)

    def calibration(self):
        lens = station.top_camera().lens
        return dict(image_size_px=[1280, 720], K=[[2*lens.fx, 0, 2*lens.cx], [0, 2*lens.fy, 2*lens.cy], [0, 0, 1]],
                    convention="Overhead image only. C is the optical centre in table coordinates. "
                               "R maps right, down, forward camera axes to table axes.",
                    C=(self.eye - [0, 0, self.world.table["height"]]).tolist(),
                    R=(self.rotation.as_matrix() * [1, -1, -1]).tolist())

    def close(self):
        self.camera = None

    def rgb(self):
        w = self.world
        w.model.bvh_refit_shapes(w.state, backend="warp")
        hands = w.state.body_q.numpy()[self.hands]
        poses = []
        for q, mount in zip(hands, self.mounts, strict=True):
            r = Rotation.from_quat(q[3:])
            poses.append(np.r_[q[:3] + r.apply(mount.pos), (r * Rotation.from_quat(mount.rot_xyzw)).as_quat()])
        self.wrists.assign(np.asarray(poses, dtype=np.float32))
        self.camera.update(w.state, self.fixed, self.overhead, color_image=self.top_rgb)
        self.camera.update(w.state, self.wrists, self.wrist, world_indices=self.world_ids, color_image=self.hand_rgb)
        top = self.top_rgb.numpy().view(np.uint8).reshape(720, 1280, 4)
        wrists = self.hand_rgb.numpy().view(np.uint8).reshape(2, 360, 640, 4)
        return np.vstack([top[:, :, :3], np.hstack(wrists)[:, :, :3]])
