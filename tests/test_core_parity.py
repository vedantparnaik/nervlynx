"""Every installed native core must act exactly like the Python one, fault for fault."""

import importlib.util
import json
import os
import subprocess
import sys
from pathlib import Path

import pytest

from robot_core.core import NATIVE_MODULES

INSTALLED = [name for name, module in NATIVE_MODULES.items() if importlib.util.find_spec(module)]
EXAMPLE = Path(__file__).resolve().parents[1] / "examples" / "live" / "rover_sim.yaml"

# Trips a breaker, starves a critical node, floods the queue, loops messages, and latches
# and clears the e-stop, then prints everything that happened.
SCENARIO = '''
import json
from robot_core.live import LiveNode, LiveRuntime
from robot_core.runtime import SimulatedClock

calls = []

class Flaky(LiveNode):
  n = 0
  def tick(self, ctx):
    self.n += 1
    if 20 <= self.n < 23:
      raise RuntimeError("sensor unplugged")
    return [("reading", "R", {"n": self.n})]
  def safe_stop(self, ctx):
    calls.append(("flaky safe_stop", ctx.now_ns))
    ctx.publish("stopped", "S", {"by": "flaky"})

class Motors(LiveNode):
  input_topics = ("reading",)
  def on_message(self, msg, ctx):
    return [("applied", "A", {"n": msg.payload["n"], "estop": ctx.estop_engaged})]
  def safe_stop(self, ctx):
    calls.append(("motors safe_stop", ctx.now_ns))
  def hard_stop(self):
    calls.append(("motors hard_stop", None))

class Echo(LiveNode):
  input_topics = ("loop",)
  n = 0
  def on_message(self, msg, ctx):
    self.n += 1
    if self.n > 200:
      return None
    return [("loop", "L", {}), ("loop", "L", {})]

rt = LiveRuntime(clock=SimulatedClock(), seed=3, max_queue_size=16, max_hops_per_step=64, breaker_threshold=3,
                 breaker_cooldown_s=0.2, topic_priority={"safety.estop": 0}, latest_topics=["pose"])
trace = []
rt.add_message_listener(lambda m: trace.append([vars(m.envelope), m.payload]))
rt.add_node("flaky", Flaky(), rate_hz=50, critical=True, stale_after_s=0.1)
rt.add_node("motors", Motors(), critical=True, stale_after_s=0.15)
rt.add_node("echo", Echo())
rt.subscribe("watch", "pose", lambda msg: calls.append(("pose", msg.payload["i"])))
rt.start()
for i in range(100):
  if i == 5:
    rt.publish_external("loop", "L", {})
  for k in range(3):
    rt.publish_external("pose", "P", {"i": 3 * i + k})
  if i in (30, 80):
    rt.request_estop("test")
  if i in (40, 60, 90):
    rt.request_estop_clear()
  rt.step()
  rt._clock.advance_ms(35 if i == 50 else 10)
rt.shutdown()
snap = rt.snapshot(fault_limit=1000)
core = snap["executor"].pop("core")
snap.pop("started_at_unix")
for node in snap["nodes"].values():
  for key in ("handler_ms", "tick_ms"):
    node[key] = node.get(key, {}).get("count")
print(json.dumps({"core": core, "calls": calls, "trace": trace, "snapshot": snap}, sort_keys=True))
'''


def _run(core: str, *args: str) -> str:
  env = {**os.environ, "NERVLYNX_CORE": core}
  return subprocess.run([sys.executable, *args], env=env, capture_output=True, text=True, check=True).stdout


def test_the_scenario_reaches_every_safety_layer():
  result = json.loads(_run("python", "-c", SCENARIO))
  kinds = {fault["kind"] for fault in result["snapshot"]["faults"]}
  assert kinds >= {"node_error", "breaker_open", "breaker_closed", "watchdog", "estop", "estop_cleared", "hop_limit", "backpressure"}


@pytest.mark.parametrize("name", INSTALLED)
def test_faults_and_messages_match_python(name):
  expected, got = json.loads(_run("python", "-c", SCENARIO)), json.loads(_run(name, "-c", SCENARIO))
  assert (expected.pop("core"), got.pop("core")) == ("python", name)
  assert got == expected


@pytest.mark.parametrize("name", INSTALLED)
def test_simulated_rover_trace_is_identical(name, tmp_path):
  traces = []
  for core in ("python", name):
    run = tmp_path / core
    _run(core, "-c", "from robot_core.cli import app; app()", "run-live", str(EXAMPLE), "--sim-time", "--duration-s", "20", "--run-dir", str(run), "--quiet")
    traces.append((run / "trace.jsonl").read_bytes())
  assert traces[0] == traces[1] and traces[0].count(b"\n") > 500
