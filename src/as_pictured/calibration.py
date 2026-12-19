"""Fixed rig geometry in the same tabletop frame as the motion commands."""
import numpy as np


def add_calibration(robot, camera, arm, table):
    origin = np.array([0., 0., table["height"]])
    # SAPIEN returns a world-to-camera transform in right/down/forward axes.
    rotation = camera.get_extrinsic_matrix()[:3, :3].T.astype(float)
    rotation[np.abs(rotation) < 5e-7] = 0
    robot.update(
        table=dict(center_m=[0, 0, 0], size_xy_m=[table["length"], table["width"]]),
        arm_base=dict(xyz_m=(arm.pose.p - origin).round(6).tolist(),
                      quat_wxyz=arm.pose.q.astype(float).round(7).tolist()),
        camera=dict(
            image_size_px=[camera.width, camera.height],
            convention="Fixed pinhole for all images, no distortion. Camera axes right, down, forward. "
                       "u right, v down. Original pixel [row, col] has center (col+0.5, row+0.5). "
                       "C is the camera center in table coordinates. R maps camera vectors to table axes.",
            K=camera.get_intrinsic_matrix().astype(float).round(6).tolist(),
            C=(camera.global_pose.p - origin).round(6).tolist(),
            R=rotation.round(7).tolist(),
        ),
        python=dict(
            runtime="Use python3 via run. NumPy, SciPy and Pillow are installed.",
            imports="from camera import project_xyz, pixel_to_xy",
            project_xyz="project_xyz(x, y, z) takes table coordinates in metres and returns (u, v) in original pixels.",
            pixel_to_xy="pixel_to_xy(u, v, z) returns (x, y) in metres on the horizontal plane at your supplied table z.",
        ),
    )
    hand = robot["gripper"]
    if hand["type"] == "linear140":
        # The most distal box on each finger is the square pad, centered at TCP height.
        finger = arm.find_link_by_name("panda_leftfinger")
        pad = max(finger.collision_shapes, key=lambda s: s.local_pose.p[2] + s.half_size[2])
        tcp = arm.find_link_by_name("panda_hand_tcp").entity_pose
        pad_in_tcp = tcp.inv() * finger.entity_pose * pad.local_pose
        touch_z = round(float(pad_in_tcp.p[2] + pad.half_size[2]), 6)
        hand["tcp"] = dict(
            definition="xyz tracks the TCP fixed to the hand. With symmetric opening along local ±y, "
                       "it is midway between the centers of the two inner pad faces.",
            pad_face_size_m=(2 * pad.half_size[[0, 2]]).astype(float).round(6).tolist(),
            top_down="With local +z straight down, fingertip clearance is TCP z minus table_touch_z_m. "
                     "This geometric reference is below the minimum Cartesian target z.",
            table_touch_z_m=touch_z,
            clearance_at_min_z_m=round(robot["workspace"]["z"][0] - touch_z, 6),
        )


def camera_module(camera):
    """The sandbox gets only the published calibration and two pure functions."""
    return f'''import numpy as np

K = np.array({camera["K"]})
C = np.array({camera["C"]})
R = np.array({camera["R"]})


def project_xyz(x, y, z):
    """Project a point in table coordinates (metres) to original image pixels."""
    p = K @ R.T @ (np.array([x, y, z]) - C)
    if not np.isfinite(p).all() or p[2] <= 0:
        raise ValueError("Expected a finite point in front of the camera")
    return p[:2] / p[2]


def pixel_to_xy(u, v, z):
    """Intersect a pixel ray with the specified horizontal plane (metres)."""
    ray = R @ np.linalg.solve(K, [u, v, 1])
    if not np.isfinite([*ray, z]).all() or abs(ray[2]) < 1e-9 or (z - C[2]) / ray[2] <= 0:
        raise ValueError("No forward intersection with the specified plane")
    return (C + ray * ((z - C[2]) / ray[2]))[:2]
'''
