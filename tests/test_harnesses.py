"""Harness contract checks. No model or credentials are required."""
from contextlib import ExitStack
from dataclasses import fields
import json
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from as_pictured import cli
from as_pictured.agents import HARNESSES, options
from simple_rua.agents import Harness, Launch, Opening


class ExampleHarness(Harness):
    """A test-only CLI that reads the two paths and emits its own JSONL format."""
    name = "test-reader"

    def version(self):
        return "fixture-1"

    def prepare(self, opening: Opening) -> Launch:
        assert self.test_url
        assert "run" in opening.tools and "get_robot_state" not in opening.tools
        code = ("import json,sys; from pathlib import Path; "
                "assert all(Path(p).read_bytes().startswith(b'\\x89PNG') for p in sys.argv[1:]); "
                "print(json.dumps({'seen':sys.argv[1:]}))")
        return Launch([sys.executable, "-ISB", "-c", code, *opening.images], self.environment(), "paths")

    @staticmethod
    def events(event):
        yield dict(event="message", text=" ".join(event["seen"]))


class HarnessContract(unittest.TestCase):
    def test_optional_native_effort(self):
        self.assertEqual(options("claude", "claude-fable-5-2", "high", suite=True),
                         ("claude-fable-5-2", "high"))
        self.assertEqual(options("claude", "claude-opus-5-5", None), ("claude-opus-5-5", None))
        with self.assertRaises(ValueError):
            options("codex", "gpt-6.3-astra", None)

    def test_register_without_changing_cli(self):
        with patch.dict(HARNESSES, {ExampleHarness.name: ExampleHarness}), patch.object(cli, "run") as run:
            cli.main(["--agent", ExampleHarness.name, "--model", "dummy", "--task", "oi_0610"])
            self.assertEqual(run.call_args.args[0].agent, ExampleHarness.name)
        self.assertNotIn(ExampleHarness.name, HARNESSES)

    def test_same_public_input_without_codex_dependency(self):
        initial = {"image_path": "../obs/start.png", "state": {"width": .1}}
        opening = Opening("Match the reference", {"limits": [0, 1]}, ("observe", "run"), initial, "../obs/goal.png")
        self.assertEqual({f.name for f in fields(opening)}, {"instruction", "robot", "tools", "initial", "goal_path"})
        self.assertEqual(opening.images, ("../obs/goal.png", "../obs/start.png"))
        with tempfile.TemporaryDirectory() as folder, ExitStack() as stack:
            out = Path(folder)
            for name in ("trace", "work", "obs"):
                (out/name).mkdir()
            for name in ("goal.png", "start.png"):
                (out/"obs"/name).write_bytes(name.encode())
            codex = HARNESSES["codex"](out, "test", "high", stack=stack).prepare(opening)
            self.assertEqual([codex.argv[i+1] for i, a in enumerate(codex.argv) if a == "--image"], list(opening.images))
            with patch("simple_rua.agents.codex.codex_argv", side_effect=AssertionError):
                for name in ("claude", "dsh", "qwen"):
                    adapter = HARNESSES[name](out, "test", None, stack=stack, test_url="http://127.0.0.1:1")
                    launch = adapter.prepare(opening)
                    if launch.stdin:
                        prompt = json.loads(launch.stdin.read_text())["message"]["content"][0]["text"]
                        self.assertEqual(prompt, codex.argv[-1])
                    else:
                        prompt = launch.argv[-1]
                    for text in (*opening.images, opening.instruction, json.dumps(opening.robot), json.dumps(initial)):
                        self.assertIn(text, prompt)
                    self.assertNotIn("call observe_goal first", prompt)
