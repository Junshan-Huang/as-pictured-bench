"""Render scoring fixtures with the actual Panda scene. No model or task score."""
import json
import sys
from pathlib import Path

import numpy as np
import sapien
from PIL import Image
from simple_rua_envs.panda.robot import observe

from as_pictured.env import make
from as_pictured.sources.organizeit import OrganizeItSource


def check(task, out):
    env = make(task.task_id)
    try:
        objs = env.scene.objects
        first = next(iter(objs.values())).entity
        original = first.pose
        frames = []
        def take(label, expected):
            poses = {k: obj.entity.pose.p.tolist() + obj.entity.pose.q.tolist() for k,obj in objs.items()}
            errors = env.scorer.compare(poses)
            score = sum(e["placed"] for e in errors.values())
            img = observe(env.scene.scene, env.camera)
            file = task.task_id + "-" + label + ".png"
            Image.fromarray(img).save(out / file)
            print(file, score, len(objs), flush=True)
            frames.append(dict(file=file, label=label, placed=score, total=len(objs), errors=errors))
            if score != expected:
                raise AssertionError(frames[-1])
        Image.fromarray(env.spec.start).save(out / (task.task_id + "-start.png"))
        take("goal", len(objs))
        first.set_pose(sapien.Pose(original.p + np.array([.1, 0, 0]), original.q))
        take("shift", len(objs)-1)
        first.set_pose(sapien.Pose(original.p) * sapien.Pose(q=[.70710678,0,0,.70710678]) *
                       sapien.Pose(q=original.q))
        take("yaw", len(objs)-1)
        first.set_pose(original)
        for _ in range(250):
            env.scene.scene.step()
        take("settled", len(objs))
        (out / (task.task_id + ".json")).write_text(json.dumps(frames, indent=2))
    finally:
        env.close()


if __name__ == "__main__":
    out = Path(sys.argv[1])
    out.mkdir(parents=True, exist_ok=True)
    for t in OrganizeItSource().tasks("organizeit_pilot3"):
        check(t, out)
