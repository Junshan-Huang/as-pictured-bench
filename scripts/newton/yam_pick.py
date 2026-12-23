"""Scripted two-bottle transfer on the original OrganizeIt oi_0401 layout."""

import asyncio
import json

from yam_arena.constants import READY


async def pick(call, update):
    async def waypoint(left, right, openings=(1., 1.)):
        point = []
        for arm, pose, gap in zip(("left", "right"), (left, right), openings, strict=True):
            joints = READY
            if pose is not None:
                x, y, z, yaw = pose
                reply = await call("solve_ik", arm=arm, x=x, y=y, z=z, yaw=yaw)
                joints = json.loads(reply.content[0].text)["joints"]
            point.extend([*joints, gap])
        reply = await call("move_j", points=[point])
        result = json.loads(reply.content[0].text)
        if "error" in result:
            raise RuntimeError(result["error"])

    await call("observe_goal")
    update("Push the notebook toward the near edge to clear both landing spots.")
    for pose in ((.176, -.146, .17, 76), (.176, -.146, .018, 76), (.115, -.203, .018, 76),
                 (.089, -.253, .018, 76), (.089, -.253, .167, 76)):
        await waypoint(None, pose, (1., .34))

    update("Approach the water bottle on the left and the yellow bottle on the right.")
    await waypoint((-.343, -.084, .205, 12), (.217, -.044, .197, -8))
    await waypoint((-.343, -.084, .156, 12), (.217, -.044, .12, -8))
    grasp = ((-.343, -.084, .109, 12), (.217, -.044, .063, -8))
    await waypoint(*grasp)
    closed = (.48, .43)
    update("Close both grippers and lift together.")
    await waypoint(*grasp, closed)
    await waypoint((-.343, -.084, .19, 12), (.217, -.044, .155, -8), closed)
    update("Turn the two wrists in opposite directions while carrying the bottles.")
    await waypoint((-.236, -.102, .19, -58), (.15, -.115, .155, 67), closed)
    above = ((-.111, -.106, .19, -132), (.092, -.105, .15, 149))
    await waypoint(*above, closed)
    place = ((-.111, -.106, .118, -132), (.092, -.105, .068, 149))
    await waypoint(*place, closed)
    update("Set the bottles down, release and withdraw.")
    await waypoint(*place)
    await waypoint(*above)
    await waypoint(None, None)
    await asyncio.sleep(1.1)
    await call("observe")
