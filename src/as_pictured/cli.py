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
import scipy
from scipy.optimize import linear_sum_assignment
import errno, os, socket
from pathlib import Path
obs = Path(os.environ['OBS'])
for module in (np, scipy, Image):
    if not Path(module.__file__).parent.parent.samefile(obs / '.python'):
        raise RuntimeError(f'Unexpected package source: {module.__file__}')
if scipy.__version__ != '1.17.1' or linear_sum_assignment([[9, 1], [2, 5]])[1].tolist() != [1, 0]:
    raise RuntimeError('SciPy preflight failed')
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
print('numpy', np.__version__, 'scipy', scipy.__version__, 'Pillow', Image.__version__, 'goal', img.size)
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
    newton = getattr(args, "newton_assets", None)
    label = f"{args.task}-{agent}" + ("-fixture" if test_url else "")
    yam = getattr(args, "robot", "panda") == "yam"
    if yam and not newton:
        raise ValueError("--robot yam requires --newton-assets")
    set_b = getattr(args, "set_b", False)
    if set_b and not newton:
        raise ValueError("--set-b requires a matching --newton-assets export")
    resume = getattr(args, "resume_from", None)
    extra = getattr(args, "extra_seconds", None)
    if (resume and not newton) or (extra is not None and (not resume or extra <= 0)):
        raise ValueError("Use --resume-from with --newton-assets and a positive --extra-seconds")
    if resume and not resume.is_file():
        raise FileNotFoundError(resume)
    out = new_folder(args.output, label)
    print(out, flush=True)
    for name in ("work", "obs", "trace", "video"):
        (out / name).mkdir(mode=0o700)
    profile_path = getattr(args, "target_profile", None)
    with stack:
        driver = None
        if newton:
            from .newton.startup import open_episode
            env = open_episode(args.task, newton, out / "trace/newton_startup.jsonl", set_b=set_b, yam=yam)
        elif profile_path:
            from simple_rua.recording.target import Camera
            from simple_rua_envs.panda.target import Profile, TargetPanda
            import tomllib

            config = tomllib.loads(profile_path.read_text())
            camera = Camera(**config.pop("camera"))
            limit = config.pop("limit_s", None)
            env = make(args.task, camera_hz=camera.hz, time_limit_s=limit)
            driver = TargetPanda(env, Profile(camera=camera, **config))
        else:
            env = make(args.task)
        stack.callback(env.close)
        if newton:
            env.configure_endpoint(resume, extra or 600)
        save_images(env.spec, out / "obs", ("goal",))
        # Scripted target probes have no run tool and never enter the leaderboard.
        # All live harnesses and standard suite audits require the sandbox.
        if adapter is not None or driver is None:
            prepare_sandbox(out, env.spec.get_robot_spec()["camera"])
        env.trace = stack.enter_context((out / "trace/poses.jsonl").open("x", buffering=1))
        meta = dict(fixture=bool(test_url), agent=agent, task=args.task, model=args.model, effort=args.effort, config=CONFIG,
                    scoring_policy=env.scorer.policy, asset_symmetries=SYMMETRIES, trajectory="trace/trajectory.parquet",
                    simple_rua=subprocess.check_output(["git", "-C", ROOT / "external/SimpleRUA",
                                                        "rev-parse", "HEAD"], text=True).strip())
        if newton:
            meta.update(experimental=True, simulator="newton", renderer=env.spec.metadata["renderer"],
                        endpoint="trace/endpoint.npz")
            if yam:
                meta["robot"] = "yam"
            if set_b:
                meta["set_b"] = env.set_b
            if resume:
                meta.update(continuation=env.spec.metadata["continuation"], time_limit_s=env.scorer.limit)
        if driver:
            meta.update(experimental=True, target_profile=env.spec.metadata["target_profile"],
                        time_limit_s=env.scorer.limit)
        harness = None
        if adapter:
            harness = adapter(out, args.model, args.effort, stack=stack, test_url=test_url, cli_path=cli_path())
            meta["version"] = harness.version()
        (out / "entry.json").write_text(json.dumps(meta, indent=2))
        policy = getattr(args, "policy", None)
        if policy and agent != "scripted":
            raise ValueError("Custom policies require --agent scripted")
        if agent == "scripted" and not policy:
            policy = "as_pictured.newton.yam:probe" if yam else "as_pictured.cli:probe"
        try:
            result = supervise(out, env, agent, policy, args.model, args.effort, stack,
                               harness=harness, driver=driver)
        finally:
            if newton and env.endpoint is not None:
                env.save_endpoint(out / meta["endpoint"])
        if env.last_report is not None:
            (out / "final.json").write_text(json.dumps(asdict(env.last_report), indent=2))
    build(out, require_mp4=True, show_context=False)
    if result["status"] not in ("finished", "environment_terminated"):
        raise RuntimeError(f"{result['status']}: inspect {out}/trace")
    if newton:
        raw = out / "raw"
        raw.mkdir()
        for name in ("poses.jsonl", "metrics.jsonl"):
            (raw / name).hardlink_to(out / "trace" / name)
    archive(out, version=env.spec.metadata["pose_trace_version"])
    export_host(out)
    if newton and not resume:
        from .leaderboard import audit
        verified = audit(out, newton=True)
        (out / "scores.json").write_text(json.dumps(verified, indent=2, allow_nan=False))
    return out


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--task", required=True)
    parser.add_argument("--agent", choices=("scripted", *HARNESSES), required=True)
    parser.add_argument("--robot", choices=("panda", "yam"), default="panda")
    backend = parser.add_mutually_exclusive_group()
    backend.add_argument("--newton-assets", type=Path, help="Run Newton with exported task folders")
    backend.add_argument("--target-profile", type=Path, help="Opt into experimental serial T execution")
    parser.add_argument("--set-b", action="store_true", help="Require the approved Set B scene pair")
    parser.add_argument("--resume-from", type=Path, help="Start a separate Newton continuation from endpoint.npz")
    parser.add_argument("--extra-seconds", type=int, help="Continuation time budget (default 600 s)")
    parser.add_argument("--policy", help="Scripted module:function")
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


if __name__ == "__main__":
    main()
