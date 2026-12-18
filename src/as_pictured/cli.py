"""Launch one audited episode using the upstream SimpleRUA supervisor."""
import argparse
from contextlib import ExitStack
from dataclasses import asdict
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys

from . import ROOT
from .agents import HARNESSES, cli_path, options
from .scoring import CONFIG
from .sources.organizeit import SYMMETRIES
from .trajectory import archive


def prepare_sandbox(out, camera):
    from simple_rua.tools import sandbox
    # The stock sandbox exposes /usr/bin/python3, not the simulator venv.
    lib = subprocess.check_output(["/usr/bin/python3", "-ISB", "-c",
        "import sys; print('python%d.%d' % sys.version_info[:2])"], text=True).strip()
    target = out / "work/.local/lib" / lib
    target.mkdir(parents=True)
    shutil.copytree(Path(sys.prefix) / "agent-site", out / "obs/.python", copy_function=os.link)
    if camera is not None:
        from .calibration import camera_module
        with (out / "obs/.python/camera.py").open("x") as module:
            module.write(camera_module(camera))
    (target / "site-packages").symlink_to("../../../../obs/.python", target_is_directory=True)
    sandbox.check(out)
    check = sandbox.run(out, """set -e
python3 - <<'PY'
from PIL import Image
import numpy as np
import errno, os, socket
from pathlib import Path
obs = Path(os.environ['OBS'])
img = Image.open(obs/'goal.png')
img.crop((0,0,16,16)).save('probe.png')
Path('probe.png').unlink()
for op in (lambda: (obs/'probe').touch(), lambda: Path('../trace').stat() and os.listdir('../trace'), socket.socket):
    try:
        op()
    except OSError as exc:
        if exc.errno not in (errno.EACCES, errno.EPERM, errno.EOPNOTSUPP):
            raise
        continue
    raise RuntimeError('Unexpected sandbox access')
print('numpy', np.__version__, 'Pillow', Image.__version__, 'goal', img.size)
PY""")
    (out / "sandbox.json").write_text(json.dumps(check, indent=2))
    if check["exit_code"]:
        raise RuntimeError(check["output"])


async def probe(call, update):
    """Scripted actuation test. No task solution or model calls."""
    update("Scripted check: read goal and camera, move in free space, cycle the gripper.")
    await call("observe_goal")
    await call("observe")
    await call("move_j", points=[[.32, -.4, 0, -2, 0, 1.6, .7854]])
    await call("gripper", width=.045)
    await call("gripper", width=.14)
    await call("move_j", points=[[.68, -.4, 0, -2, 0, 1.6, .7854]])
    await call("observe")
    update("Camera and actions checked. This run is excluded from the leaderboard.")


def run(args, *, test_url=None):
    from simple_rua.runner import new_folder, save_images, supervise
    from simple_rua.replay.export import build
    from .env import make
    from .host import export_host
    agent = args.agent
    stack = ExitStack()
    adapter = None if agent == "scripted" else HARNESSES[agent]
    if adapter:
        options(agent, args.model, args.effort)
    label = f"{args.task}-{agent}" + ("-fixture" if test_url else "")
    out = new_folder(args.output, label)
    print(out, flush=True)
    for name in ("work", "obs", "trace", "video"):
        (out / name).mkdir(mode=0o700)
    with stack:
        env = make(args.task)
        stack.callback(env.close)
        save_images(env.spec, out / "obs", ("goal",))
        prepare_sandbox(out, env.spec.get_robot_spec()["camera"])
        env.trace = stack.enter_context((out / "trace/poses.jsonl").open("x", buffering=1))
        meta = dict(fixture=bool(test_url), agent=agent, task=args.task, model=args.model, effort=args.effort, config=CONFIG,
                    asset_symmetries=SYMMETRIES, trajectory="trace/trajectory.parquet",
                    simple_rua=subprocess.check_output(["git", "-C", ROOT / "external/SimpleRUA",
                                                        "rev-parse", "HEAD"], text=True).strip())
        harness = None
        if adapter:
            harness = adapter(out, args.model, args.effort, stack=stack, test_url=test_url, cli_path=cli_path())
            meta["version"] = harness.version()
        (out / "entry.json").write_text(json.dumps(meta, indent=2))
        result = supervise(out, env, agent, "as_pictured.cli:probe" if agent == "scripted" else None,
                           args.model, args.effort, stack, harness=harness)
        if env.last_report is not None:
            (out / "final.json").write_text(json.dumps(asdict(env.last_report), indent=2))
    build(out, require_mp4=True, show_context=False)
    if result["status"] not in ("finished", "environment_terminated"):
        raise RuntimeError(f"{result['status']}: inspect {out}/trace")
    archive(out)
    export_host(out)
    return out


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--task", required=True)
    parser.add_argument("--agent", choices=("scripted", *HARNESSES), required=True)
    parser.add_argument("--model")
    parser.add_argument("--effort")
    parser.add_argument("--output", type=Path, default=ROOT / "output")
    args = parser.parse_args(argv)
    if args.agent != "scripted":
        try:
            options(args.agent, args.model, args.effort)
        except ValueError as error:
            parser.error(str(error))
    run(args)
