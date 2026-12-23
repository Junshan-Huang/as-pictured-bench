"""Exercise live Cartesian tracking, a contact-driven lift, release and wrist protection on oi_0930."""

async def pick(call, update):
    update("Pick and transfer the pen holder with the original six commands from the Set B reference.")
    await call("observe_goal")
    await call("observe")
    await call("move_xyzyaw", points=[[.4735, .277, .25, -51], [.4735, .277, .16, -51]])
    await call("move_xyzyaw", points=[[.4735, .277, .08, -51]])
    await call("gripper", width=.07)
    await call("move_xyzyaw", points=[[.4735, .277, .11, -51], [.4925, .1316, .11, -51],
                                      [.4925, .1316, .082, -51]])
    await call("gripper", width=.14)
    await call("move_xyzyaw", points=[[.4925, .1316, .2, -51]])
    await call("observe")
    update("Check wrist protection against the rim of the pen holder.")
    await call("gripper", width=.085)
    await call("move_xyzyaw", points=[[.4925, .1316, .16, -51], [.4925, .1316, .03, -51]])
    await call("observe")
