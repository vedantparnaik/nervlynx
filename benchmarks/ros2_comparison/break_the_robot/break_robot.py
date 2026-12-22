"""Break a driving rover on NervLynx and on ROS 2, and time how long its motors keep power.

Each run starts one rover, waits until it has driven steadily, injects one fault, and
watches a simulated motor board for up to 10 s. The board is a socket in this process, so
it outlives whatever happens to the robot, and it holds the last value written to each
pin, as a PWM chip does. Source ROS 2 and build ros2_rover first; see README.md.
Standard library only, Linux only.
"""

from __future__ import annotations

import argparse
import json
import os
import platform
import queue
import random
import re
import shutil
import signal
import socket
import statistics
import subprocess
import sys
import tempfile
import threading
import time
from dataclasses import dataclass
from pathlib import Path

HERE = Path(__file__).resolve().parent
NODES = ("imu", "lidar", "obstacle", "controller", "motors")
MOTOR_PINS, HEARTBEAT_PIN = (12, 13, 18, 19), 26
SETTLE_S = 2.0  # drive this long without a stop before breaking anything
WATCH_S = 10.0  # give up on a robot that still drives after this
QUIET_S = 3.0  # call it stopped once the motors stayed off this long (NervLynx retries a failing node after 2 s)
CUTOFF_S = 0.1  # the simulated heartbeat circuit: power goes off this long after the last rising edge


@dataclass(frozen=True)
class Variant:
  key: str
  label: str
  kind: str  # nervlynx, rclpy, rclcpp, or ros2_control
  processes: int
  guard: str = "none"
  faults: tuple[str, ...] | None = None  # only these faults


@dataclass(frozen=True)
class Fault:
  key: str
  label: str
  signal: int | None = None  # sent to `target`; without one, the rover's own code injects the fault
  target: str = ""


FAULTS = (
  Fault("controller_raises", "Controller throws an exception"),
  Fault("controller_hangs", "Controller stuck in a loop"),
  Fault("controller_hangs_gil", "Controller stuck in C code that holds Python's lock"),
  Fault("controller_killed", "Controller's process killed", signal.SIGKILL, "controller"),
  Fault("controller_frozen", "Controller's process frozen", signal.SIGSTOP, "controller"),
  Fault("motors_killed", "Motor driver's process killed", signal.SIGKILL, "motors"),
  Fault("motors_frozen", "Motor driver's process frozen", signal.SIGSTOP, "motors"),
  Fault("imu_silent", "IMU goes silent"),
  Fault("lidar_silent", "LiDAR goes silent"),
  Fault("ctrl_c", "Ctrl-C (a normal stop)", signal.SIGINT, "all"),
)

VARIANTS = (
  Variant("nervlynx", "NervLynx", "nervlynx", 1),
  Variant("nervlynx_mesh", "NervLynx over its UDP mesh", "nervlynx", 5),
  Variant("nervlynx_class", "NervLynx, controller as a `LiveNode` class", "nervlynx", 1, faults=("lidar_silent",)),
  Variant("ros2_control", "ROS 2, `diff_drive_controller` with its defaults", "ros2_control", 5),
  Variant("ros2_control_guarded", "ROS 2, `diff_drive_controller`, protections on", "ros2_control", 5, "timeouts"),
  Variant("rclcpp", "ROS 2 C++, own motor driver", "rclcpp", 5),
  Variant("rclcpp_timeouts", "ROS 2 C++, own motor driver, timeouts added", "rclcpp", 5, "timeouts"),
  Variant("rclcpp_qos", "ROS 2 C++, own motor driver, QoS events added", "rclcpp", 5, "qos"),
  Variant("rclpy", "ROS 2 Python, own motor driver", "rclpy", 5),
  Variant("rclpy_timeouts", "ROS 2 Python, own motor driver, timeouts added", "rclpy", 5, "timeouts"),
  Variant("rclpy_qos", "ROS 2 Python, own motor driver, QoS events added", "rclpy", 5, "qos"),
  Variant("rclcpp_one", "ROS 2 C++, one process", "rclcpp", 1),
  Variant("rclcpp_one_timeouts", "ROS 2 C++, one process, timeouts and threads added", "rclcpp", 1, "timeouts"),
  Variant("rclpy_one", "ROS 2 Python, one process", "rclpy", 1),
  Variant("rclpy_one_timeouts", "ROS 2 Python, one process, timeouts and threads added", "rclpy", 1, "timeouts"),
)


def applies(variant: Variant, fault: Fault) -> bool:
  if variant.faults is not None:
    return fault.key in variant.faults
  if fault.key == "controller_hangs_gil":  # C++ has no such lock
    return variant.kind in ("nervlynx", "rclpy")
  # In one process, killing or freezing the motor driver is the same event as the controller.
  return not (variant.processes == 1 and fault.target == "motors")


class Board:
  """The motor board: holds each pin's last value and logs every change."""

  def __init__(self, path: Path) -> None:
    self.pins: dict[int, float] = {}
    self.power: list[tuple[int, bool]] = []  # (time, whether any motor pin is on), on each change
    self.edges: list[int] = []  # rising edges of the heartbeat pin
    self.fault_ns: int | None = None
    self.lock = threading.Lock()
    self.socket = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    self.socket.bind(str(path))
    self.thread = threading.Thread(target=self._receive, daemon=True)
    self.thread.start()

  def _receive(self) -> None:
    while True:
      words = self.socket.recv(256).split()
      if words[0] == b"quit":
        return
      with self.lock:
        if words[0] == b"fault":
          self.fault_ns = int(words[1])
          continue
        pin, value, at = int(words[1]), float(words[2]), int(words[3])
        if pin == HEARTBEAT_PIN:
          if value and not self.pins.get(pin):
            self.edges.append(at)
          self.pins[pin] = value
          continue
        self.pins[pin] = value
        on = any(self.pins.get(p) for p in MOTOR_PINS)
        if not self.power or self.power[-1][1] != on:
          self.power.append((at, on))

  def driving_for_s(self) -> float:
    """How long the motors have been on without a break (negative: off for that long)."""
    with self.lock:
      if not self.power:
        return 0.0
      at, on = self.power[-1]
      age = (time.monotonic_ns() - at) / 1e9
      return age if on else -age

  def close(self, path: Path) -> None:
    with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as s:
      s.sendto(b"quit", str(path))
    self.thread.join()
    self.socket.close()


def nervlynx_commands(variant: Variant, args: argparse.Namespace, work: Path, slot: int) -> dict[str, list[str]]:
  project = work / "rover"
  shutil.copytree(HERE / "nervlynx_rover", project, ignore=shutil.ignore_patterns("__pycache__"))
  config = project / "robot.yaml"
  text = config.read_text(encoding="utf-8")
  if variant.key == "nervlynx_class":
    text = text.replace("plugin: controller}", "plugin: class_controller}")
  if variant.processes > 1:
    text = re.sub(r"\{name: (\w+), plugin", lambda m: f"{{name: {m[1]}, placement: {'motors' if m[1] == 'heartbeat' else m[1]}, plugin", text)
    text = text.replace("- name: motors\n", "- name: motors\n    placement: motors\n")
    text += "\ndevices:\n" + "".join(f"  {n}: {{description: one process}}\n" for n in NODES)
    text += f"mesh: {{transport: udp, interface: 127.0.0.1, port: {17447 + slot}}}\n"
  config.write_text(text, encoding="utf-8")
  port = 9300 + 10 * slot
  base = [str(args.nervlynx_bin / "nervlynx"), "run", str(config), "--host", "127.0.0.1"]
  if variant.processes == 1:
    return {"all": base + ["--port", str(port), "--run-dir", str(work / "run")]}
  return {n: base + ["--device", n, "--port", str(port + i), "--run-dir", str(work / f"run-{n}")] for i, n in enumerate(NODES)}


def ros2_commands(variant: Variant, args: argparse.Namespace, work: Path) -> dict[str, list[str]]:
  base = [args.ros_python, str(HERE / "rclpy_rover.py")] if variant.kind == "rclpy" else [str(args.ros2_install / "lib/break_rover/rover")]
  if variant.processes == 1:
    return {"all": base}
  commands = {n: base + [n] for n in NODES}
  if variant.kind == "ros2_control":
    config = work / "controllers.yaml"
    text = (HERE / "ros2_rover/config/controllers.yaml").read_text(encoding="utf-8")
    if variant.guard != "none":
      text += "    cmd_vel_timeout: 0.25\n"
    config.write_text(text, encoding="utf-8")
    urdf = (HERE / "ros2_rover/config/rover.urdf").read_text(encoding="utf-8")
    description = work / "description.yaml"
    description.write_text(json.dumps({"robot_state_publisher": {"ros__parameters": {"robot_description": urdf}}}), encoding="utf-8")
    ros = Path(os.environ["CONDA_PREFIX"] if "CONDA_PREFIX" in os.environ else f"/opt/ros/{os.environ['ROS_DISTRO']}")
    commands["controller"] += ["--ros-args", "-r", "cmd_drive:=/diff_drive_controller/cmd_vel"]
    commands["motors"] = [str(ros / "lib/controller_manager/ros2_control_node")]
    commands["description"] = [str(ros / "lib/robot_state_publisher/robot_state_publisher"), "--ros-args", "--params-file", str(description)]
    commands["spawner"] = [str(ros / "lib/controller_manager/spawner"), "diff_drive_controller", "--param-file", str(config)]
  return commands


def stop_times(board: Board, fault_ns: int, end_ns: int) -> dict[str, float | None]:
  """When power went off for good, in ms after the fault. None: still on at the end."""
  at, on = board.power[-1]
  stop_ms = None if on else max(0.0, (at - fault_ns) / 1e6)
  cutoff_ms = None
  if board.edges:
    cut = board.edges[-1] + int(CUTOFF_S * 1e9)
    cutoff_ms = max(0.0, (cut - fault_ns) / 1e6) if cut < end_ns else None
    if stop_ms is not None:
      cutoff_ms = stop_ms if cutoff_ms is None else min(stop_ms, cutoff_ms)
  return {"stop_ms": stop_ms, "stop_with_cutoff_ms": cutoff_ms}


def run_once(variant: Variant, fault: Fault, args: argparse.Namespace, slot: int) -> dict[str, float | int | None]:
  with tempfile.TemporaryDirectory(prefix="break-") as tmp:
    work = Path(tmp)
    trigger, board_path = work / "trigger", work / "board"
    board = Board(board_path)
    env = {
      **os.environ,
      "BENCH_BOARD": str(board_path),
      "BENCH_TRIGGER": str(trigger),
      "BENCH_FAULT": "" if fault.signal else fault.key,
      "BENCH_GUARD": variant.guard,
      "ROS_LOG_DIR": str(work / "ros"),
      "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST",
      "ROS_DOMAIN_ID": str(args.domain_id + slot),
    }
    if variant.kind == "nervlynx":  # keep the sourced ROS 2 out of NervLynx's Python
      env.pop("LD_LIBRARY_PATH", None)
      env["PYTHONPATH"] = str(HERE / "sim")
      commands = nervlynx_commands(variant, args, work, slot)
    else:
      env["PYTHONPATH"] = os.pathsep.join(filter(None, [str(HERE / "sim"), env.get("PYTHONPATH")]))
      env["AMENT_PREFIX_PATH"] = os.pathsep.join(filter(None, [str(args.ros2_install), env.get("AMENT_PREFIX_PATH")]))
      env["LD_LIBRARY_PATH"] = os.pathsep.join(filter(None, [str(args.ros2_install / "lib"), env.get("LD_LIBRARY_PATH")]))
      commands = ros2_commands(variant, args, work)
    log = (work / "log.txt").open("w+")
    procs = {n: subprocess.Popen(c, env=env, cwd=work, stdout=log, stderr=subprocess.STDOUT) for n, c in commands.items()}
    robot = [p for n, p in procs.items() if n != "spawner"]
    try:
      deadline = time.monotonic() + 45
      settle_s = SETTLE_S + random.uniform(0, 0.2)  # hit the control loops at a random moment
      while board.driving_for_s() < settle_s:
        if time.monotonic() > deadline:
          raise RuntimeError("the rover never drove steadily")
        time.sleep(0.005)
      if any(p.poll() is not None for p in robot):
        raise RuntimeError("a process exited before the fault")
      false_stops = sum(not on for _, on in board.power[1:])
      edge_gap_ms = max(((b - a) / 1e6 for a, b in zip(board.edges, board.edges[1:])), default=None)

      if fault.signal is None:
        trigger.touch()
        while board.fault_ns is None:
          if time.monotonic() > deadline + 5:
            raise RuntimeError("the fault was never injected")
          time.sleep(0.005)
        fault_ns = board.fault_ns
      else:
        targets = robot if fault.target == "all" else [procs.get(fault.target) or procs["all"]]
        fault_ns = time.monotonic_ns()
        for p in targets:
          p.send_signal(fault.signal)
      while time.monotonic_ns() - fault_ns < WATCH_S * 1e9 and board.driving_for_s() > -QUIET_S:
        time.sleep(0.02)
      end_ns = time.monotonic_ns()
      with board.lock:
        after = [on for at, on in board.power if at >= fault_ns]
        times = stop_times(board, fault_ns, end_ns)
      return {**times, "restarts": sum(after), "stops_before_fault": false_stops, "longest_heartbeat_gap_ms": edge_gap_ms}
    except Exception as exc:
      log.seek(0)
      raise RuntimeError(f"{variant.key}/{fault.key} failed: {exc}\n{log.read()[-3000:]}") from exc
    finally:
      for p in procs.values():
        if p.poll() is None:
          p.kill()
        p.wait()
      board.close(board_path)
      log.close()


def show(values: list[float | None]) -> str:
  stopped = [v for v in values if v is not None]
  if not stopped:
    return "**never**"
  text = f"{statistics.median(stopped) / 1e3:.2f} s"
  return text if len(stopped) == len(values) else f"{text}, **never in {len(values) - len(stopped)} of {len(values)}**"


def table(results: dict[str, dict[str, list[dict]]]) -> str:
  """Median time from the fault until the motors lost power for good."""
  faults = [f for f in FAULTS if any(f.key in r for r in results.values())]
  rows = ["| | " + " | ".join(f.label for f in faults) + " |", "| --- |" + " ---: |" * len(faults)]
  for variant in VARIANTS:
    if variant.key not in results:
      continue
    circuits = (False, True) if variant.kind == "nervlynx" and variant.faults is None else (False,)
    for circuit in circuits:
      cells = []
      for fault in faults:
        key = fault.key
        if variant.processes == 1 and fault.target == "motors":
          key = key.replace("motors", "controller")
        runs = results[variant.key].get(key)
        cells.append(show([r["stop_with_cutoff_ms" if circuit else "stop_ms"] for r in runs]) if runs else "")
      rows.append(f"| {variant.label}{' + simulated heartbeat circuit' if circuit else ''} | " + " | ".join(cells) + " |")
  return "\n".join(rows)


def machine() -> dict[str, object]:
  cpu = re.search(r"model name\s*: (.*)", Path("/proc/cpuinfo").read_text())
  return {
    "cpu": cpu[1] if cpu else platform.processor(),
    "cores": os.cpu_count(),
    "arch": platform.machine(),
    "kernel": platform.release(),
    "ros_distro": os.environ.get("ROS_DISTRO"),
  }


def main() -> None:
  parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
  parser.add_argument("--nervlynx-bin", type=Path, help="bin/ of the virtualenv NervLynx is installed in.")
  parser.add_argument("--ros2-install", type=Path, help="Where ros2_rover was installed.")
  parser.add_argument("--ros-python", default="python3", help="Python that can import rclpy.")
  parser.add_argument("--only", nargs="+", choices=[v.key for v in VARIANTS], metavar="VARIANT", help="Variants to run.")
  parser.add_argument("--faults", nargs="+", choices=[f.key for f in FAULTS], metavar="FAULT", help="Faults to inject.")
  parser.add_argument("--repeats", type=int, default=10)
  parser.add_argument("--jobs", type=int, default=1, help="Rovers to run at once. More than one can add delay.")
  parser.add_argument("--domain-id", type=int, default=40, help="First ROS_DOMAIN_ID; each job uses its own.")
  parser.add_argument("--output-json", type=Path)
  parser.add_argument("--show", type=Path, help="Only print the table for this results file.")
  args = parser.parse_args()
  if args.show:
    print(table(json.loads(args.show.read_text(encoding="utf-8"))["results"]))
    return
  if not args.nervlynx_bin or not args.ros2_install:
    parser.error("--nervlynx-bin and --ros2-install are required")
  args.nervlynx_bin = args.nervlynx_bin.absolute()  # not resolve(): venv scripts can be symlinks
  args.ros2_install = args.ros2_install.absolute()

  pairs = [(v, f) for v in VARIANTS for f in FAULTS if applies(v, f)]
  pairs = [(v, f) for v, f in pairs if (not args.only or v.key in args.only) and (not args.faults or f.key in args.faults)]
  work: queue.Queue = queue.Queue()
  for _ in range(args.repeats):  # shuffled within each repeat, so slow drift hits every variant alike
    for pair in random.sample(pairs, len(pairs)):
      work.put(pair)
  results: dict[str, dict[str, list[dict]]] = {v.key: {} for v in VARIANTS if any(v is p[0] for p in pairs)}
  errors: list[str] = []

  def worker(slot: int) -> None:
    while not errors:
      try:
        variant, fault = work.get_nowait()
      except queue.Empty:
        return
      try:
        result = run_once(variant, fault, args, slot)
      except Exception as exc:
        errors.append(str(exc))
        return
      results[variant.key].setdefault(fault.key, []).append(result)
      print(f"left={work.qsize()} {variant.key} {fault.key} {json.dumps(result)}", file=sys.stderr, flush=True)

  threads = [threading.Thread(target=worker, args=(slot,)) for slot in range(args.jobs)]
  for t in threads:
    t.start()
  for t in threads:
    t.join()
  if errors:
    raise SystemExit("\n".join(errors))
  print(table(results))
  if args.output_json is not None:
    payload = {
      "benchmark": "break_the_robot",
      "repeats": args.repeats,
      "jobs": args.jobs,
      "watch_s": WATCH_S,
      "machine": machine(),
      "generated_at_epoch_s": time.time(),
      "results": results,
    }
    args.output_json.parent.mkdir(parents=True, exist_ok=True)
    args.output_json.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
  main()
