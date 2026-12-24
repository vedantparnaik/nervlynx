"""Run one small rover workload on NervLynx and on ROS 2, and measure memory, CPU, and latency.

Source ROS 2 first, build rclcpp_rover, then see README.md. Every variant runs the same
five nodes (imu, lidar, obstacle filter, controller, motor sink) at the same rates, one
variant at a time. Uses only the standard library and /proc, so Linux only.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import platform
import re
import shutil
import signal
import statistics
import subprocess
import sys
import tempfile
import time
from dataclasses import dataclass
from pathlib import Path

HERE = Path(__file__).resolve().parent
NODES = ("imu", "lidar", "obstacle", "controller", "motors")
IMU_HZ, SCAN_HZ = 100, 10
# Always set: with it unset, ROS 2 quietly falls back to another middleware if Fast DDS is missing.
FASTDDS = {"RMW_IMPLEMENTATION": "rmw_fastrtps_cpp"}
CYCLONE = {"RMW_IMPLEMENTATION": "rmw_cyclonedds_cpp"}
PYTHON_CORE, RUST_CORE, CPP_CORE = ((("NERVLYNX_CORE", core),) for core in ("python", "rust", "cpp"))  # docs/NATIVE_CORE.md


@dataclass(frozen=True)
class Variant:
  key: str
  label: str
  kind: str  # nervlynx, rclpy, or rclcpp
  processes: int
  env: tuple[tuple[str, str], ...] = ()
  flags: tuple[str, ...] = ()


VARIANTS = (
  Variant("nervlynx", "NervLynx, as shipped (dashboard + trace recording)", "nervlynx", 1, PYTHON_CORE, ("shipped",)),
  Variant("nervlynx_rust", "NervLynx with the Rust core, as shipped", "nervlynx", 1, RUST_CORE, ("shipped", "native")),
  Variant("nervlynx_cpp", "NervLynx with the C++ core, as shipped", "nervlynx", 1, CPP_CORE, ("shipped", "native")),
  Variant("nervlynx_bare", "NervLynx, no dashboard or recording", "nervlynx", 1, PYTHON_CORE),
  Variant("nervlynx_rust_bare", "NervLynx with the Rust core, no dashboard or recording", "nervlynx", 1, RUST_CORE, ("native",)),
  Variant("nervlynx_cpp_bare", "NervLynx with the C++ core, no dashboard or recording", "nervlynx", 1, CPP_CORE, ("native",)),
  Variant("rclpy", "ROS 2 Python (rclpy)", "rclpy", 1),
  Variant("rclpy_events", "ROS 2 Python (rclpy), experimental EventsExecutor", "rclpy", 1, env=(("BENCH_EXECUTOR", "events"),)),
  Variant("rclcpp", "ROS 2 C++ (rclcpp), composed", "rclcpp", 1),
  Variant("rclcpp_events", "ROS 2 C++ (rclcpp), composed, experimental EventsExecutor", "rclcpp", 1, env=(("BENCH_EXECUTOR", "events"),)),
  Variant("nervlynx_mesh", "NervLynx over its UDP mesh", "nervlynx", 5, PYTHON_CORE),
  Variant("rclpy_multi", "ROS 2 Python (rclpy)", "rclpy", 5),
  Variant("rclcpp_multi", "ROS 2 C++ (rclcpp)", "rclcpp", 5),
  Variant("rclpy_cyclone", "ROS 2 Python (rclpy), Cyclone DDS", "rclpy", 1, env=tuple(CYCLONE.items())),
  Variant("rclcpp_cyclone", "ROS 2 C++ (rclcpp), composed, Cyclone DDS", "rclcpp", 1, env=tuple(CYCLONE.items())),
  Variant("rclpy_multi_cyclone", "ROS 2 Python (rclpy), Cyclone DDS", "rclpy", 5, env=tuple(CYCLONE.items())),
  Variant("rclcpp_multi_cyclone", "ROS 2 C++ (rclcpp), Cyclone DDS", "rclcpp", 5, env=tuple(CYCLONE.items())),
)


def nervlynx_project(work: Path, scale: float, mesh: bool) -> Path:
  """Copy the project with its rates scaled, and for the mesh one device per node."""
  project = work / "nervlynx_rover"
  shutil.copytree(HERE / "nervlynx_rover", project, ignore=shutil.ignore_patterns("__pycache__"))
  config = project / "robot.yaml"
  text = config.read_text(encoding="utf-8")
  text = re.sub(r"rate_hz: (\d+)", lambda m: f"rate_hz: {float(m[1]) * scale:g}", text)
  if mesh:
    text = re.sub(r"\{name: (\w+),", r"{name: \1, placement: \1,", text)
    text += "\ndevices:\n" + "".join(f"  {n}: {{description: one process}}\n" for n in NODES)
    text += "mesh: {transport: udp, interface: 127.0.0.1}\n"
  config.write_text(text, encoding="utf-8")
  return config


def commands(variant: Variant, args: argparse.Namespace, work: Path, scale: float) -> list[list[str]]:
  if variant.kind == "nervlynx":
    config = nervlynx_project(work, scale, variant.processes > 1)
    if "shipped" in variant.flags:
      return [[str(args.nervlynx_bin / "nervlynx"), "run", str(config), "--run-dir", str(work / "run")]]
    base = [str(args.nervlynx_bin / "robot-core"), "run-live", str(config), "--no-server", "--no-record"]
    if variant.processes == 1:
      return [base + ["--run-dir", str(work / "run")]]
    return [base + ["--device", n, "--run-dir", str(work / f"run-{n}")] for n in NODES]
  base = [args.ros_python, str(HERE / "rclpy_rover.py")] if variant.kind == "rclpy" else [str(args.rover)]
  return [base] if variant.processes == 1 else [base + [n] for n in NODES]


def cpu_ns(pids: list[int]) -> int:
  """CPU time of every thread, in ns. /proc/<pid>/stat only counts whole 10 ms ticks."""
  total = 0
  for pid in pids:
    for task in Path(f"/proc/{pid}/task").iterdir():
      total += int((task / "schedstat").read_text().split()[0])
  return total


def memory_mb(pids: list[int]) -> dict[str, float]:
  """RSS counts shared libraries once per process; PSS splits them between the processes."""
  totals = {"Rss": 0, "Pss": 0}
  for pid in pids:
    for line in Path(f"/proc/{pid}/smaps_rollup").read_text().splitlines():
      key, _, rest = line.partition(":")
      if key in totals:
        totals[key] += int(rest.split()[0])
  return {"rss_mb": totals["Rss"] / 1024, "pss_mb": totals["Pss"] / 1024}


def percentile(values: list[int], q: float) -> float:
  ordered = sorted(values)
  return ordered[min(len(ordered) - 1, math.ceil(q * len(ordered)) - 1)]


def stop(procs: list[subprocess.Popen], attempts: int = 6, wait_s: float = 10.0) -> None:
  """Ctrl-C every process. Repeated, because rclpy now and then misses one and waits forever."""
  for _ in range(attempts):
    running = [p for p in procs if p.poll() is None]
    for p in running:
      p.send_signal(signal.SIGINT)
    deadline = time.monotonic() + wait_s
    for p in running:
      try:
        p.wait(timeout=max(0.0, deadline - time.monotonic()))
      except subprocess.TimeoutExpired:
        pass
    if all(p.poll() is not None for p in procs):
      return
  raise RuntimeError(f"still running after {attempts} interrupts")


class RunFailed(Exception):
  """One run crashed, hung, or delivered nothing."""


def run_once(variant: Variant, args: argparse.Namespace, scale: float) -> dict[str, float]:
  with tempfile.TemporaryDirectory(prefix="nlx-ros2-") as tmp:
    work = Path(tmp)
    out = work / "latency.json"
    env = {**os.environ, "BENCH_SCALE": f"{scale:g}", "BENCH_OUT": str(out), "ROS_LOG_DIR": str(work / "ros"), **FASTDDS, **dict(variant.env)}
    env["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    env["ROS_DOMAIN_ID"] = str(args.domain_id)
    if variant.kind == "nervlynx":  # keep the sourced ROS 2 out of NervLynx's Python
      env.pop("PYTHONPATH", None)
      env.pop("LD_LIBRARY_PATH", None)
    cmds = commands(variant, args, work, scale)
    log = (work / "log.txt").open("w+")
    started_ns = time.monotonic_ns()
    procs = [subprocess.Popen(cmd, env=env, cwd=work, stdout=log, stderr=subprocess.STDOUT) for cmd in cmds]
    try:
      time.sleep(args.warmup_s)
      pids = [p.pid for p in procs]
      if any(p.poll() is not None for p in procs):
        raise RuntimeError("a process exited during warm-up")
      cpu0, t0 = cpu_ns(pids), time.monotonic_ns()
      time.sleep(args.seconds)
      cpu1, t1 = cpu_ns(pids), time.monotonic_ns()
      memory = memory_mb(pids)
      stop(procs)
      logs = json.loads(out.read_text(encoding="utf-8"))
    except Exception as exc:
      log.seek(0)
      raise RunFailed(f"{variant.key} failed: {exc}\n{log.read()[-4000:]}") from exc
    finally:
      for p in procs:
        if p.poll() is None:
          p.kill()
          p.wait()
      log.close()

  window_s = (t1 - t0) / 1e9
  result = {
    **memory,
    "cpu_pct_of_one_core": 100 * (cpu1 - cpu0) / (t1 - t0),
    "first_command_s": (logs["cmd"]["received_ns"][0] - started_ns) / 1e9,
  }
  for topic, hz in (("cmd", IMU_HZ), ("obstacle", SCAN_HZ)):
    lat = [l for r, l in zip(logs[topic]["received_ns"], logs[topic]["latency_ns"]) if t0 <= r < t1]
    if not lat:
      raise RunFailed(f"{variant.key}: no {topic} messages arrived in the measured window")
    result[f"{topic}_delivered_pct"] = 100 * len(lat) / (hz * scale * window_s)
    result[f"{topic}_p50_us"] = percentile(lat, 0.50) / 1e3
    result[f"{topic}_p99_us"] = percentile(lat, 0.99) / 1e3
    result[f"{topic}_max_us"] = max(lat) / 1e3
  return {k: round(v, 3) for k, v in result.items()}


def machine() -> dict[str, object]:
  lscpu = subprocess.run(["lscpu"], capture_output=True, text=True, env={**os.environ, "LC_ALL": "C"}).stdout
  cpu = re.search(r"Model name:\s*(.*)", lscpu)  # /proc/cpuinfo has no model name on ARM
  board = Path("/proc/device-tree/model")  # boards such as the Raspberry Pi name themselves here
  return {
    "board": board.read_text().rstrip("\0") if board.exists() else None,
    "cpu": cpu[1] if cpu else None,
    "cores": os.cpu_count(),
    "arch": platform.machine(),
    "kernel": platform.release(),
    "ros_distro": os.environ.get("ROS_DISTRO"),
  }


def table(results: dict[str, list[dict[str, float]]]) -> str:
  rows = [
    "| Variant | Processes | Memory (PSS) | CPU, one core | IMU to motor p50 / p99 | Scan to motor p50 / p99 | Commands delivered |",
    "| --- | ---: | ---: | ---: | ---: | ---: | ---: |",
  ]
  for variant in VARIANTS:
    if not results.get(variant.key):
      continue
    mid = {k: statistics.median(run[k] for run in results[variant.key]) for k in results[variant.key][0]}
    rows.append(
      f"| {variant.label} | {variant.processes} | {mid['pss_mb']:.0f} MB | {mid['cpu_pct_of_one_core']:.1f}% "
      f"| {mid['cmd_p50_us'] / 1e3:.2f} / {mid['cmd_p99_us'] / 1e3:.2f} ms "
      f"| {mid['obstacle_p50_us'] / 1e3:.2f} / {mid['obstacle_p99_us'] / 1e3:.2f} ms | {mid['cmd_delivered_pct']:.0f}% |"
    )
  return "\n".join(rows)


def main() -> None:
  keys = [v.key for v in VARIANTS]
  default = [v.key for v in VARIANTS if "native" not in v.flags]
  parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
  parser.add_argument("--nervlynx-bin", type=Path, required=True, help="bin/ of the virtualenv NervLynx is installed in.")
  parser.add_argument("--ros-python", default="python3", help="Python that can import rclpy.")
  parser.add_argument("--rover", type=Path, default=HERE / "rclcpp_rover" / "build" / "rover", help="The built rclcpp_rover.")
  parser.add_argument("--only", nargs="+", choices=keys, default=default, metavar="VARIANT", help=f"Variants to run: {', '.join(keys)}. Native cores must be named.")
  parser.add_argument("--scale", type=float, default=1.0, help="Multiply every rate (1 = 100 Hz IMU, 10 Hz LiDAR).")
  parser.add_argument("--repeats", type=int, default=5)
  parser.add_argument("--seconds", type=float, default=20.0, help="Measured time per run.")
  parser.add_argument("--warmup-s", type=float, default=5.0, help="Start-up and discovery time before measuring.")
  parser.add_argument("--domain-id", type=int, default=77, help="ROS_DOMAIN_ID, to stay clear of other ROS 2 processes.")
  parser.add_argument("--output-json", type=Path, default=None)
  args = parser.parse_args()
  signal.signal(signal.SIGINT, signal.default_int_handler)  # a background shell ignores it, and children would inherit that
  args.nervlynx_bin = args.nervlynx_bin.absolute()  # not resolve(): venv scripts can be symlinks
  args.rover = args.rover.absolute()

  chosen = [v for v in VARIANTS if v.key in args.only]
  results: dict[str, list[dict[str, float]]] = {v.key: [] for v in chosen}
  failures: list[dict[str, object]] = []
  for repeat in range(args.repeats):  # interleaved and alternating, so slow drift hits every variant alike
    for variant in chosen if repeat % 2 == 0 else reversed(chosen):
      try:
        result = run_once(variant, args, args.scale)
      except RunFailed as exc:  # keep the rest of a long benchmark
        failures.append({"variant": variant.key, "repeat": repeat + 1, "error": str(exc)})
        print(f"repeat={repeat + 1} {exc}", file=sys.stderr, flush=True)
        continue
      results[variant.key].append(result)
      print(f"repeat={repeat + 1} {variant.key} {json.dumps(result)}", file=sys.stderr, flush=True)
  print(table(results))

  if args.output_json is not None:
    payload = {
      "benchmark": "ros2_comparison",
      "scale": args.scale,
      "seconds": args.seconds,
      "repeats": args.repeats,
      "machine": machine(),
      "generated_at_epoch_s": time.time(),
      "results": results,
      "failures": failures,
    }
    args.output_json.parent.mkdir(parents=True, exist_ok=True)
    args.output_json.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    print(f"wrote_metrics_json={args.output_json}", file=sys.stderr)
  if failures:
    raise SystemExit(f"{len(failures)} run(s) failed: {', '.join(sorted({str(f['variant']) for f in failures}))}")


if __name__ == "__main__":
  main()
