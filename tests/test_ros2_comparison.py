"""The NervLynx side of benchmarks/ros2_comparison (ROS 2 itself is not needed here)."""

import importlib.util
import json
import sys
from pathlib import Path

import pytest

from robot_core.live_config import build_live_runtime, validate_live_config
from robot_core.project import load_project
from robot_core.runtime import SimulatedClock

COMPARE = Path(__file__).resolve().parents[1] / "benchmarks" / "ros2_comparison" / "compare.py"


@pytest.fixture(scope="module")
def compare():
  spec = importlib.util.spec_from_file_location("ros2_compare", COMPARE)
  module = importlib.util.module_from_spec(spec)
  sys.modules[spec.name] = module  # dataclasses look their module up here
  spec.loader.exec_module(module)
  yield module
  del sys.modules[spec.name]


def test_every_command_and_obstacle_reaches_the_motors(compare, tmp_path, monkeypatch):
  out = tmp_path / "latency.json"
  monkeypatch.setenv("BENCH_OUT", str(out))
  cfg, registry, problems = load_project(compare.nervlynx_project(tmp_path, 2, mesh=False))
  assert problems + validate_live_config(cfg, registry) == []
  runtime = build_live_runtime(cfg, registry, clock=SimulatedClock())
  runtime.run(duration_s=0.999)
  logs = json.loads(out.read_text(encoding="utf-8"))
  assert len(logs["cmd"]["latency_ns"]) == 200
  assert len(logs["obstacle"]["latency_ns"]) == 20


def test_mesh_project_puts_each_node_on_its_own_device(compare, tmp_path):
  cfg, registry, problems = load_project(compare.nervlynx_project(tmp_path, 1, mesh=True))
  assert problems + validate_live_config(cfg, registry) == []
  assert [n["placement"] for n in cfg["nodes"]] == list(compare.NODES) == list(cfg["devices"])


def test_percentile(compare):
  values = list(range(100, 0, -1))
  assert compare.percentile(values, 0.50) == 50
  assert compare.percentile(values, 0.99) == 99
