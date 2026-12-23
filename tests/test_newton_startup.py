"""Unscored Newton renderer startup traces can be checked without CUDA."""

import json
import os
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import patch

from as_pictured.newton.startup import open_episode


class TestNewtonStartup(TestCase):
    def test_phase_order_and_cache_overrides(self):
        def build(task, assets, *, mark, set_b):
            mark("world")
            mark("ovrtx_init")
            return (task, assets)

        fake = SimpleNamespace(NewtonEpisode=build)
        with TemporaryDirectory() as temp, patch.dict(sys.modules, {"as_pictured.newton.environment": fake}):
            trace = Path(temp) / "startup.jsonl"
            cache = {"XDG_CACHE_HOME": temp, "WARP_CACHE_PATH": temp + "/warp"}
            with patch.dict(os.environ, cache):
                self.assertEqual(open_episode("test", "assets", trace), ("test", "assets"))
                for name, value in cache.items():
                    self.assertEqual(os.environ[name], value)
            rows = list(map(json.loads, trace.read_text().splitlines()))
            self.assertEqual([r["phase"] for r in rows], ["import", "world", "ovrtx_init", "ready"])
            self.assertEqual(rows[0]["ovrtx_cache_base"], temp + "/ovrtx")
            self.assertEqual(rows[0]["warp_cache_override"], temp + "/warp")
            stamps = [r["mono_ns"] for r in rows]
            self.assertEqual(stamps, sorted(stamps))
            with self.assertRaises(FileExistsError):
                open_episode("test", "assets", trace)

    def test_failure_preserves_last_started_phase(self):
        def fail(task, assets, *, mark, set_b):
            mark("ovrtx_init")
            self.assertIn("ovrtx_init", trace.read_text())
            raise RuntimeError("renderer failed")

        fake = SimpleNamespace(NewtonEpisode=fail)
        with TemporaryDirectory() as temp, patch.dict(sys.modules, {"as_pictured.newton.environment": fake}):
            trace = Path(temp) / "startup.jsonl"
            with self.assertRaisesRegex(RuntimeError, "renderer failed"):
                open_episode("test", "assets", trace)
            rows = list(map(json.loads, trace.read_text().splitlines()))
            self.assertEqual([r["phase"] for r in rows], ["import", "ovrtx_init", "error"])
            self.assertEqual(rows[-1]["exception"], "RuntimeError")

    def test_close_releases_graphics_once_before_encoding(self):
        events = []

        def renderer(*, config):
            self.assertIs(config.keep_system_alive, False)
            return SimpleNamespace(destroy=lambda: events.append("release"))

        fake = SimpleNamespace(Renderer=renderer, RendererConfig=SimpleNamespace)
        with patch.dict(sys.modules, {"ovrtx": fake, "warp": SimpleNamespace()}):
            from as_pictured.newton.rtx import RTX
            camera = RTX.__new__(RTX)
            camera.frame = 81
            camera.viewer = SimpleNamespace(close=lambda: events.append("close"))
            camera.close()
            camera.close()
        self.assertEqual(events, ["close", "release"])
