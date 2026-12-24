"""The NervLynx side of benchmarks/ros2_comparison/break_the_robot (ROS 2 is not needed here)."""

import importlib.util
import sys
from argparse import Namespace
from pathlib import Path

import pytest

SCRIPT = Path(__file__).resolve().parents[1] / "benchmarks" / "ros2_comparison" / "break_the_robot" / "break_robot.py"
pytestmark = pytest.mark.skipif(not sys.platform.startswith("linux"), reason="the benchmark is Linux only")


@pytest.fixture(scope="module")
def bench():
  spec = importlib.util.spec_from_file_location("break_robot", SCRIPT)
  module = importlib.util.module_from_spec(spec)
  sys.modules[spec.name] = module  # dataclasses look their module up here
  spec.loader.exec_module(module)
  module.SETTLE_S, module.WATCH_S, module.QUIET_S = 0.5, 1.5, 0.5
  yield module
  del sys.modules[spec.name]


def run(bench, fault_key):
  fault = next(f for f in bench.FAULTS if f.key == fault_key)
  return bench.run_once(bench.VARIANTS[0], fault, Namespace(nervlynx_bin=Path(sys.executable).parent, domain_id=0), slot=0)


def test_a_raising_controller_trips_the_deadman(bench):
  assert 200 < run(bench, "controller_raises")["stop_ms"] < 1000


def test_a_frozen_process_needs_the_heartbeat_circuit(bench):
  result = run(bench, "controller_frozen")
  assert result["stop_ms"] is None
  assert result["stop_with_cutoff_ms"] <= 1000 * bench.CUTOFF_S


def test_stop_time_is_the_last_time_power_went_off(bench):
  board = Namespace(power=[(0, True), (5_000_000, False), (7_000_000, True), (9_000_000, False)], edges=[])
  assert bench.stop_times(board, 1_000_000, 10**10)["stop_ms"] == 8.0
  board.power.append((11_000_000, True))
  assert bench.stop_times(board, 1_000_000, 10**10)["stop_ms"] is None
