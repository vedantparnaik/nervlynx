"""The hot-path interface (docs/NATIVE_CORE.md), checked on whichever core NERVLYNX_CORE picks."""

import os
import random
import subprocess
import sys
import threading
import time

import pytest

from robot_core import core
from robot_core._core_py import Histogram as PyHistogram
from robot_core.live import LiveNode, LiveRuntime
from robot_core.runtime import RuntimeMessage, SimulatedClock, SystemClock


class Talker(LiveNode):
  def tick(self, ctx):
    return [("a", "A", {"n": 1})]


class Echo(LiveNode):
  input_topics = ("a",)

  def on_message(self, msg, ctx):
    ctx.publish("nested", "N", {"from": msg.envelope.sequence})
    return [("b", "B", {"n": msg.payload["n"] + 1})]


def _graph(**kwargs):
  rt = LiveRuntime(clock=SimulatedClock(), seed=7, **kwargs)
  seen = []
  rt.add_message_listener(seen.append)
  return rt, seen


def test_messages_carry_sequences_traces_and_order():
  rt, seen = _graph()
  rt.add_node("talk", Talker(), rate_hz=10)
  rt.add_node("echo", Echo())
  rt.run(duration_s=0.25)
  assert all(type(m) is RuntimeMessage for m in seen)
  assert [(m.envelope.topic, m.envelope.source, m.envelope.sequence) for m in seen] == [
    (topic, source, n) for n in (1, 2, 3) for topic, source in (("a", "talk"), ("nested", "echo"), ("b", "echo"))
  ]
  traces = [m.envelope.trace_id for m in seen]
  assert traces[0] == traces[1] == traces[2] != traces[3]
  assert traces[0] == f"{random.Random(7).getrandbits(128):032x}"
  snap = rt.snapshot()
  assert snap["executor"]["core"] == core.CORE
  assert snap["messages"] == {"published": 9, "delivered": 3, "dropped": 0, "conflated": 0}
  assert snap["topics"]["b"]["last"] == {"n": 2} and snap["topics"]["b"]["last_source"] == "echo"


def test_priority_then_arrival_order():
  rt, _ = _graph(topic_priority={"urgent": 0})
  got = []
  for topic in ("x", "urgent"):
    rt.subscribe("sink", topic, lambda msg: got.append((msg.envelope.topic, msg.payload["i"])))
  for i in range(3):
    rt.publish_external("x", "X", {"i": i})
    rt.publish_external("urgent", "U", {"i": i})
  rt.step()
  assert got == [("urgent", 0), ("urgent", 1), ("urgent", 2), ("x", 0), ("x", 1), ("x", 2)]


def test_exceptions_reach_the_breaker_but_interrupts_propagate():
  rt, _ = _graph(breaker_threshold=2)
  errors = [ValueError("bad"), KeyboardInterrupt()]

  def handler(msg):
    raise errors[msg.payload["i"]]

  rt.subscribe("sink", "x", handler)
  rt.publish_external("x", "X", {"i": 0})
  rt.step()
  assert rt.snapshot()["nodes"]["sink"]["last_error"] == "ValueError: bad"
  rt.publish_external("x", "X", {"i": 1})
  with pytest.raises(KeyboardInterrupt):
    rt.step()
  node = rt.snapshot()["nodes"]["sink"]
  assert node["errors"] == 1 and node["handler_ms"]["count"] == 2


def test_malformed_output_raises_the_same_way():
  rt, _ = _graph()
  rt.subscribe("sink", "x", lambda msg: [("only", "two")])
  rt.publish_external("x", "X", {})
  with pytest.raises(ValueError):
    rt.step()


def test_replaced_methods_are_called():
  rt, seen = _graph()
  node = rt.add_node("talk", Talker(), rate_hz=10)
  rt.step()
  node.tick = lambda ctx: [("patched", "P", {})]
  rt.run(duration_s=0.15)
  assert [m.envelope.topic for m in seen] == ["a", "patched"]


def test_histogram_matches_python():
  ours, reference = core.Histogram(), PyHistogram()
  rng = random.Random(1)
  for _ in range(3000):
    value = rng.expovariate(1000)
    ours.observe(value)
    reference.observe(value)
  assert ours.summary() == reference.summary()
  assert ours.prometheus_snapshot() == reference.prometheus_snapshot()
  assert ours.buckets == reference.buckets and ours.count == 3000


def test_waker_ends_a_sleep_early_and_lets_other_threads_run():
  clock, wake = SystemClock(), core.Waker()
  threading.Timer(0.05, wake.set).start()
  started = time.monotonic()
  clock.sleep_until_ns(time.monotonic_ns() + 2_000_000_000, wake)
  assert time.monotonic() - started < 1.0
  assert wake.is_set()
  wake.clear()
  target = time.monotonic_ns() + 20_000_000
  clock.sleep_until_ns(target, wake)
  assert time.monotonic_ns() >= target and not wake.is_set()


def test_counters_do_not_lose_updates_across_threads():
  counter = core.Counter()
  threads = [threading.Thread(target=lambda: [counter.inc() for _ in range(20_000)]) for _ in range(4)]
  for t in threads:
    t.start()
  for t in threads:
    t.join()
  assert counter.value == 80_000.0


def test_a_named_core_never_falls_back():
  for choice, ok in (("python", True), ("fortran", False)):
    env = {**os.environ, "NERVLYNX_CORE": choice}
    result = subprocess.run([sys.executable, "-c", "from robot_core.core import CORE; print(CORE)"], env=env, capture_output=True, text=True)
    assert (result.returncode == 0) is ok
  with pytest.raises(ImportError):
    core.select("missing")


def test_one_late_wake_up_does_not_turn_sleeping_into_spinning():
  clock = SystemClock()
  clock._oversleep_ns = 5_000_000.0  # as after a few very late wake-ups
  for _ in range(200):
    clock.sleep_until_ns(time.monotonic_ns() + 500_000)
  assert clock._oversleep_ns < 500_000
