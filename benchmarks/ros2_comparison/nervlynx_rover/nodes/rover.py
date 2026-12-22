"""The comparison workload on NervLynx. rclpy_rover.py and rclcpp_rover/ do the same work."""

import json
import math
import os
import time
from array import array

from nervlynx import LiveNode, node

BEAMS = 360
SCANS = [[2.0 + 0.5 * math.sin(math.radians(i * 3 + k * 20)) for i in range(BEAMS)] for k in range(18)]


@node(outputs="imu")
def imu_source(*, state):
  stamp_ns = time.monotonic_ns()
  n = state["n"] = state.get("n", 0) + 1
  return {"stamp_ns": stamp_ns, "accel": [0.0, 0.0, 9.81], "gyro": [0.0, 0.0, 0.1 * math.sin(n * 0.01)]}


@node(outputs="scan")
def lidar_source(*, state):
  stamp_ns = time.monotonic_ns()
  n = state["n"] = state.get("n", 0) + 1
  return {
    "stamp_ns": stamp_ns,
    "angle_min": -math.pi,
    "angle_increment": 2 * math.pi / BEAMS,
    "range_min": 0.05,
    "range_max": 12.0,
    "ranges": SCANS[n % len(SCANS)],
  }


@node(inputs=["scan"], outputs="obstacle")
def obstacle_filter(scan):
  """Nearest return in the 60 degrees ahead."""
  return {"stamp_ns": scan["stamp_ns"], "distance_m": min(scan["ranges"][150:210])}


@node
class Controller(LiveNode):
  """Holds heading with the gyro and slows down near obstacles, once per IMU reading."""

  input_topics = ("imu", "obstacle")

  def __init__(self):
    self.distance_m = math.inf

  def on_message(self, msg, ctx):
    if msg.envelope.topic == "obstacle":
      self.distance_m = msg.payload["distance_m"]
      return None
    linear = 0.5 if self.distance_m > 0.8 else 0.1
    return [("cmd.drive", "Drive", {"stamp_ns": msg.payload["stamp_ns"], "linear": linear, "angular": -0.8 * msg.payload["gyro"][2]})]


@node
class MotorSink(LiveNode):
  """Stands in for the motor driver, and records how old each command and obstacle is on arrival."""

  input_topics = ("cmd.drive", "obstacle")

  def __init__(self):
    self.log = {"cmd.drive": (array("q"), array("q")), "obstacle": (array("q"), array("q"))}

  def on_message(self, msg, ctx):
    now = time.monotonic_ns()
    received, latency = self.log[msg.envelope.topic]
    received.append(now)
    latency.append(now - msg.payload["stamp_ns"])

  def teardown(self, ctx):
    names = {"cmd.drive": "cmd", "obstacle": "obstacle"}
    out = {names[t]: {"received_ns": list(r), "latency_ns": list(l)} for t, (r, l) in self.log.items()}
    with open(os.environ["BENCH_OUT"], "w", encoding="utf-8") as f:
      json.dump(out, f)
