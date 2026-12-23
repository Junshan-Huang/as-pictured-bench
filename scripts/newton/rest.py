"""PhysX reference for the same static resets as physics.py."""

import argparse
import json
from pathlib import Path

import numpy as np
from export import make, pose, sapien
from scipy.spatial.transform import Rotation
from simple_rua_envs.panda.robot import PHYSICS_HZ


def check(folder, out):
    meta = json.loads((folder / "scene.json").read_text())
    env = make(folder.name)
    objects = env.scene.objects

    def snapshot():
        return np.concatenate([env.arm.qpos, *[pose(objects[k].entity.pose) for k in meta["start"]]])

    for which in ["start", "goal"]:
        for k, v in meta[which].items():
            o = objects[k].entity
            o.set_pose(sapien.Pose(v[:3], [v[6], *v[3:6]]))
            body = o.find_component_by_type(sapien.physx.PhysxRigidDynamicComponent)
            body.set_linear_velocity([0.0, 0.0, 0.0])
            body.set_angular_velocity([0.0, 0.0, 0.0])
        env.arm.qpos = meta["home"]
        env.arm.qvel = np.zeros(9)
        q = [snapshot()]
        for _ in range(5 * PHYSICS_HZ):
            env.arm.qf = env.arm.compute_passive_force()
            env.scene.scene.step()
            q.append(snapshot())
        np.savez_compressed(out / f"{folder.name}_{which}.npz", q=q, dt=1.0 / PHYSICS_HZ)
        p = np.array(q)[:, 9:].reshape(len(q), -1, 7)
        delta = np.linalg.norm(p[-1, :, :3] - p[0, :, :3], axis=-1) * 1000
        angle = np.degrees(
            (Rotation.from_quat(p[-1, :, 3:]) * Rotation.from_quat(p[0, :, 3:]).inv()).magnitude()
        )
        last = env.scorer.compare(
            dict(zip(meta["start"], p[-1, :, [0, 1, 2, 6, 3, 4, 5]].T.tolist(), strict=True))
        )
        print(
            folder.name, which, delta.max(), angle.max(), sum(r["placed"] for r in last.values()), len(last)
        )
        (out / f"{folder.name}_{which}.json").write_text(
            json.dumps(
                {
                    "objects": [
                        {
                            "slot": k,
                            "mm": float(delta[i]),
                            "degrees": float(angle[i]),
                            "placed_after": last[k]["placed"],
                        }
                        for i, k in enumerate(meta["start"])
                    ]
                },
                indent=2,
            )
        )
    env.close()


if __name__ == "__main__":
    a = argparse.ArgumentParser()
    a.add_argument("folder", type=Path)
    a.add_argument("output", type=Path)
    args = a.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    check(args.folder, args.output)
