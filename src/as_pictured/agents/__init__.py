"""Benchmark defaults and the locally installed CLIs. SimpleRUA owns all adapters."""
import os

from simple_rua.agents import HARNESSES

from .. import ROOT

DEFAULTS = {"codex": ("gpt-6.3-astra", "high"), "claude": ("claude-opus-5-5", None)}


def options(name, model, effort, *, suite=False):
    if name not in HARNESSES:
        raise ValueError(f"Unknown harness {name}")
    if suite:
        default_model, default_effort = DEFAULTS.get(name, (None, None))
        model, effort = model or default_model, effort or default_effort
    if not model or (HARNESSES[name].efforts and not effort):
        raise ValueError("Specify --model and any supported --effort for a reproducible run")
    return HARNESSES[name].options(model, effort)


def cli_path():
    prefix = ROOT / "external/agent-cli"
    paths = [prefix / p for p in ("bin", "node_modules/node-linux-x64/bin", "node_modules/.bin")]
    return os.pathsep.join([*map(str, paths), os.environ["PATH"]])
