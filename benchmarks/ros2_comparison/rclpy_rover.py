"""The comparison workload on ROS 2 in Python: `rclpy_rover.py [node ...]` (default: every node)."""

import json
import math
import os
import sys
import time
from array import array

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import Imu, LaserScan, Range

SCALE = float(os.environ.get("BENCH_SCALE", "1"))
BEAMS = 360
# array('f') is rclpy's fast path for float32[]; a plain list is checked element by element.
SCANS = [array("f", [2.0 + 0.5 * math.sin(math.radians(i * 3 + k * 20)) for i in range(BEAMS)]) for k in range(18)]


def set_stamp(header, stamp_ns):
  header.stamp.sec, header.stamp.nanosec = divmod(stamp_ns, 1_000_000_000)


def get_stamp(header):
  return header.stamp.sec * 1_000_000_000 + header.stamp.nanosec


class ImuSource(Node):
  def __init__(self):
    super().__init__("imu")
    self.n = 0
    self.pub = self.create_publisher(Imu, "imu", 10)
    self.create_timer(1 / (100 * SCALE), self.tick)

  def tick(self):
    stamp_ns = time.monotonic_ns()
    self.n += 1
    msg = Imu()
    set_stamp(msg.header, stamp_ns)
    msg.linear_acceleration.z = 9.81
    msg.angular_velocity.z = 0.1 * math.sin(self.n * 0.01)
    self.pub.publish(msg)


class LidarSource(Node):
  def __init__(self):
    super().__init__("lidar")
    self.n = 0
    self.pub = self.create_publisher(LaserScan, "scan", 10)
    self.create_timer(1 / (10 * SCALE), self.tick)

  def tick(self):
    stamp_ns = time.monotonic_ns()
    self.n += 1
    msg = LaserScan()
    set_stamp(msg.header, stamp_ns)
    msg.angle_min = -math.pi
    msg.angle_increment = 2 * math.pi / BEAMS
    msg.range_min = 0.05
    msg.range_max = 12.0
    msg.ranges = SCANS[self.n % len(SCANS)]
    self.pub.publish(msg)


class ObstacleFilter(Node):
  def __init__(self):
    super().__init__("obstacle")
    self.pub = self.create_publisher(Range, "obstacle", 10)
    self.create_subscription(LaserScan, "scan", self.on_scan, 10)

  def on_scan(self, scan):
    msg = Range()
    msg.header.stamp = scan.header.stamp
    msg.range = min(scan.ranges[150:210])
    self.pub.publish(msg)


class Controller(Node):
  def __init__(self):
    super().__init__("controller")
    self.distance_m = math.inf
    self.pub = self.create_publisher(TwistStamped, "cmd_drive", 10)
    self.create_subscription(Imu, "imu", self.on_imu, 10)
    self.create_subscription(Range, "obstacle", self.on_obstacle, 10)

  def on_obstacle(self, msg):
    self.distance_m = msg.range

  def on_imu(self, imu):
    msg = TwistStamped()
    msg.header.stamp = imu.header.stamp
    msg.twist.linear.x = 0.5 if self.distance_m > 0.8 else 0.1
    msg.twist.angular.z = -0.8 * imu.angular_velocity.z
    self.pub.publish(msg)


class MotorSink(Node):
  def __init__(self):
    super().__init__("motors")
    self.log = {"cmd": (array("q"), array("q")), "obstacle": (array("q"), array("q"))}
    self.create_subscription(TwistStamped, "cmd_drive", lambda m: self.record("cmd", m), 10)
    self.create_subscription(Range, "obstacle", lambda m: self.record("obstacle", m), 10)

  def record(self, topic, msg):
    now = time.monotonic_ns()
    received, latency = self.log[topic]
    received.append(now)
    latency.append(now - get_stamp(msg.header))

  def save(self):
    out = {t: {"received_ns": list(r), "latency_ns": list(l)} for t, (r, l) in self.log.items()}
    with open(os.environ["BENCH_OUT"], "w", encoding="utf-8") as f:
      json.dump(out, f)


NODES = {"imu": ImuSource, "lidar": LidarSource, "obstacle": ObstacleFilter, "controller": Controller, "motors": MotorSink}


def make_executor():
  if os.environ.get("BENCH_EXECUTOR") == "events":
    from rclpy.experimental import EventsExecutor

    return EventsExecutor()
  return SingleThreadedExecutor()


def main():
  rclpy.init()
  executor = make_executor()
  nodes = [NODES[name]() for name in (sys.argv[1:] or NODES)]
  for node in nodes:
    executor.add_node(node)
  try:
    executor.spin()
  except (KeyboardInterrupt, ExternalShutdownException):
    pass
  except Exception:  # Ctrl-C can also surface as an RCLError from the wait it interrupted
    if rclpy.ok():
      raise
  for node in nodes:
    if isinstance(node, MotorSink):
      node.save()


if __name__ == "__main__":
  main()
