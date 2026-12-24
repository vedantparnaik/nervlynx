"""The rover on ROS 2 in Python: `rclpy_rover.py [node ...]` (default: every node).

BENCH_GUARD picks the protections: none, timeouts (hand-written age checks), or qos
(deadline and liveliness events). The limits match NervLynx's defaults.
"""

import math
import os
import sys
from array import array

import rclpy
from bench_board import controller_faults, fault_now
from geometry_msgs.msg import TwistStamped
from gpiozero import PWMOutputDevice
from rclpy.duration import Duration
from rclpy.event_handler import SubscriptionEventCallbacks
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile
from sensor_msgs.msg import Imu, LaserScan, Range

GUARD = os.environ.get("BENCH_GUARD", "none")
COMMAND_TIMEOUT_S = 0.25
SENSOR_TIMEOUT_S = 1.0
BEAMS = 360
SCANS = [array("f", [2.0 + 0.5 * math.sin(math.radians(i * 3 + k * 20)) for i in range(BEAMS)]) for k in range(18)]


def qos(timeout_s):
  profile = QoSProfile(depth=10)
  if GUARD == "qos":
    profile.deadline = profile.liveliness_lease_duration = Duration(seconds=timeout_s)
  return profile


def on_silence(callback):
  """Call `callback` when a topic misses its deadline or loses its last live publisher."""
  if GUARD != "qos":
    return None
  return SubscriptionEventCallbacks(
    deadline=lambda _: callback(),
    liveliness=lambda event: callback() if event.alive_count == 0 else None,
  )


class ImuSource(Node):
  def __init__(self):
    super().__init__("imu")
    self.n = 0
    self.pub = self.create_publisher(Imu, "imu", qos(SENSOR_TIMEOUT_S))
    self.create_timer(1 / 100, self.tick)

  def tick(self):
    if fault_now("imu_silent"):
      return
    self.n += 1
    msg = Imu()
    msg.header.stamp = self.get_clock().now().to_msg()
    msg.linear_acceleration.z = 9.81
    msg.angular_velocity.z = 0.1 * math.sin(self.n * 0.01)
    self.pub.publish(msg)


class LidarSource(Node):
  def __init__(self):
    super().__init__("lidar")
    self.n = 0
    self.pub = self.create_publisher(LaserScan, "scan", 10)
    self.create_timer(1 / 10, self.tick)

  def tick(self):
    if fault_now("lidar_silent"):
      return
    self.n += 1
    msg = LaserScan()
    msg.header.stamp = self.get_clock().now().to_msg()
    msg.ranges = SCANS[self.n % len(SCANS)]
    self.pub.publish(msg)


class ObstacleFilter(Node):
  def __init__(self):
    super().__init__("obstacle")
    self.pub = self.create_publisher(Range, "obstacle", qos(SENSOR_TIMEOUT_S))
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
    self.obstacle_at = None
    self.pub = self.create_publisher(TwistStamped, "cmd_drive", qos(COMMAND_TIMEOUT_S))
    self.create_subscription(Imu, "imu", self.on_imu, qos(SENSOR_TIMEOUT_S))
    self.create_subscription(
      Range, "obstacle", self.on_obstacle, qos(SENSOR_TIMEOUT_S), event_callbacks=on_silence(self.obstacle_lost)
    )

  def on_obstacle(self, msg):
    self.distance_m = msg.range
    self.obstacle_at = self.get_clock().now()

  def obstacle_lost(self):
    self.obstacle_at = None

  def on_imu(self, imu):
    controller_faults()
    if GUARD != "none" and self.obstacle_at is None:
      return
    if GUARD == "timeouts" and self.get_clock().now() - self.obstacle_at > Duration(seconds=SENSOR_TIMEOUT_S):
      return
    msg = TwistStamped()
    msg.header.stamp = self.get_clock().now().to_msg()
    msg.twist.linear.x = 0.5 if self.distance_m > 0.8 else 0.1
    msg.twist.angular.z = -0.8 * imu.angular_velocity.z
    self.pub.publish(msg)


class MotorDriver(Node):
  """A hand-written motor driver, as in many hobby rovers: each command sets the PWM pins."""

  def __init__(self):
    super().__init__("motors")
    self.sides = [(PWMOutputDevice(12), PWMOutputDevice(13)), (PWMOutputDevice(18), PWMOutputDevice(19))]
    self.command_at = None
    self.create_subscription(
      TwistStamped, "cmd_drive", self.on_command, qos(COMMAND_TIMEOUT_S), event_callbacks=on_silence(self.stop)
    )
    if GUARD == "timeouts":
      self.create_timer(1 / 50, self.check_age)

  def on_command(self, msg):
    self.command_at = self.get_clock().now()
    linear, angular = msg.twist.linear.x, msg.twist.angular.z
    self.drive(linear - angular, linear + angular)

  def check_age(self):
    if self.command_at is not None and self.get_clock().now() - self.command_at > Duration(seconds=COMMAND_TIMEOUT_S):
      self.stop()

  def drive(self, *speeds):
    for (forward, reverse), speed in zip(self.sides, speeds):
      forward.value = min(max(speed, 0.0), 1.0)
      reverse.value = min(max(-speed, 0.0), 1.0)

  def stop(self):
    self.drive(0.0, 0.0)


NODES = {"imu": ImuSource, "lidar": LidarSource, "obstacle": ObstacleFilter, "controller": Controller, "motors": MotorDriver}


def main():
  rclpy.init()
  # With guards on, nodes sharing a process get threads, so one hung callback cannot block the rest.
  executor = SingleThreadedExecutor() if GUARD == "none" else MultiThreadedExecutor()
  for node in [NODES[name]() for name in (sys.argv[1:] or NODES)]:
    executor.add_node(node)
  try:
    executor.spin()
  except (KeyboardInterrupt, ExternalShutdownException):
    pass


if __name__ == "__main__":
  main()
