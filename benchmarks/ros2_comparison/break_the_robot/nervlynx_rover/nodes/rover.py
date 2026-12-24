"""The rover on NervLynx, written the way its docs say to: plain @node functions."""

import math

from bench_board import controller_faults, fault_now
from nervlynx import LiveNode, node

BEAMS = 360
SCANS = [[2.0 + 0.5 * math.sin(math.radians(i * 3 + k * 20)) for i in range(BEAMS)] for k in range(18)]


@node(outputs="imu", rate_hz=100)
def imu_source(*, state):
  if fault_now("imu_silent"):
    return None
  n = state["n"] = state.get("n", 0) + 1
  return {"accel": [0.0, 0.0, 9.81], "gyro": [0.0, 0.0, 0.1 * math.sin(n * 0.01)]}


@node(outputs="scan", rate_hz=10)
def lidar_source(*, state):
  if fault_now("lidar_silent"):
    return None
  n = state["n"] = state.get("n", 0) + 1
  return {"ranges": SCANS[n % len(SCANS)]}


@node(inputs=["scan"], outputs="obstacle")
def obstacle_filter(scan):
  return {"distance_m": min(scan["ranges"][150:210])}


def drive_command(gyro_z, distance_m):
  return {"linear": 0.5 if distance_m > 0.8 else 0.1, "angular": -0.8 * gyro_z}


@node(inputs=["imu", "obstacle"], outputs="cmd.drive")
def controller(imu, obstacle):
  controller_faults()
  return drive_command(imu["gyro"][2], obstacle["distance_m"])


@node
class ClassController(LiveNode):
  """The same controller as a LiveNode class, which has no max_age_s check on its inputs."""

  input_topics = ("imu", "obstacle")

  def __init__(self):
    self.distance_m = math.inf

  def on_message(self, msg, ctx):
    if msg.envelope.topic == "obstacle":
      self.distance_m = msg.payload["distance_m"]
      return None
    controller_faults()
    return [("cmd.drive", "Drive", drive_command(msg.payload["gyro"][2], self.distance_m))]
