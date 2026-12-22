"""Run a TurtleBot3 Burger's job on NervLynx and on ROS 2 under a memory cap.

  sudo -E python3 study.py --cap-mb 1024 512 --repeats 5 --seconds 120 --out results/arm64.json

Each run gets its own Linux control group: the kernel enforces the cap (with no swap),
counts the memory and CPU of everything in it, and says if it killed anything. The
imitation robot (fake_burger.py) runs outside it. Source ROS 2 and the TurtleBot3
workspace first. Needs root and cgroup v2. See README.md for the rules.
"""

from __future__ import annotations

import argparse
import json
import os
import re
import shutil
import signal
import statistics
import subprocess
import sys
import tempfile
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
CGROUPS = Path("/sys/fs/cgroup")
COMMAND_HZ = 10
PASS_COMMANDS = 0.95
VARIANTS = {
  "nervlynx": "NervLynx, as installed",
  "nervlynx_tuned": "NervLynx, tuned (C++ core, no dashboard or recording)",
  "ros2": "ROS 2, as shipped",
  "ros2_tuned": "ROS 2, tuned (C++, Cyclone DDS)",
}


def cgroup(name: str, cap_mb: int | None) -> Path:
  (CGROUPS / "cgroup.subtree_control").write_text("+memory +cpu")
  group = CGROUPS / name
  group.mkdir()
  if cap_mb:
    (group / "memory.max").write_text(str(cap_mb * 1024 * 1024))
    (group / "memory.swap.max").write_text("0")
  return group


def stat(group: Path, file: str) -> dict[str, int]:
  return {k: int(v) for k, v in (line.split() for line in (group / file).read_text().splitlines())}


def pss_mb(group: Path) -> dict[str, float]:
  """Memory in use by each program, with shared libraries split between the processes using them."""
  out: dict[str, float] = {}
  for pid in (group / "cgroup.procs").read_text().split():
    try:
      kb = int(re.search(r"^Pss:\s+(\d+)", Path(f"/proc/{pid}/smaps_rollup").read_text(), re.M)[1])  # type: ignore[index]
      name = Path(f"/proc/{pid}/comm").read_text().strip()
      out[name] = round(out.get(name, 0.0) + kb / 1024, 2)
    except (OSError, TypeError):
      pass  # it just exited
  return out


def commands(variant: str, work: Path, args: argparse.Namespace) -> list[list[str]]:
  board, lidar = work / "burger" / "opencr", work / "burger" / "lidar"
  if variant.startswith("nervlynx"):
    subprocess.run([str(args.nervlynx_bin / "nervlynx"), "new", "burger-project", "--template", "turtlebot3", "--dir", str(work)], check=True, stdout=subprocess.DEVNULL)
    config = work / "burger-project" / "robot.yaml"
    text = config.read_text().replace("backend: auto", "backend: gpiozero")  # this isn't a Pi, but use the real drivers
    text = text.replace("params: {port: auto}", f"params: {{port: {board}}}").replace("model: ld19, port: auto", f"model: ld19, port: {lidar}")
    config.write_text(text)
    if variant == "nervlynx_tuned":
      return [[str(args.nervlynx_bin / "robot-core"), "run-live", str(config), "--no-server", "--no-record", "--run-dir", str(work / "run")]]
    return [[str(args.nervlynx_bin / "nervlynx"), "run", str(config), "--run-dir", str(work / "run")]]
  share = subprocess.run(["ros2", "pkg", "prefix", "--share", "turtlebot3_bringup"], check=True, capture_output=True, text=True).stdout.strip()
  params = Path(share) / "param" / "burger.yaml"
  if variant == "ros2":
    # On Jazzy the base listens for TwistStamped, but this example publishes Twist. One setting makes them match.
    plain = work / "burger.yaml"
    plain.write_text(params.read_text().replace("enable_stamped_cmd_vel: true", "enable_stamped_cmd_vel: false"))
    return [
      ["ros2", "launch", "turtlebot3_bringup", "robot.launch.py", f"usb_port:={board}", f"tb3_param_dir:={plain}"],
      ["ros2", "run", "turtlebot3_example", "turtlebot3_obstacle_detection"],
    ]
  lib = {p: Path(subprocess.run(["ros2", "pkg", "prefix", p], check=True, capture_output=True, text=True).stdout.strip()) / "lib" / p for p in ("turtlebot3_node", "ld08_driver")}
  return [
    [str(lib["turtlebot3_node"] / "turtlebot3_ros"), "-i", str(board), "--ros-args", "--params-file", str(params), "-p", "namespace:=''"],
    [str(lib["ld08_driver"] / "ld08_driver"), "--ros-args", "-p", "frame_id:=base_scan"],
    [str(args.tuned / "obstacle_detection")],
  ]


def run_once(variant: str, cap_mb: int | None, args: argparse.Namespace) -> dict[str, object]:
  work = Path(tempfile.mkdtemp(prefix="burger-"))
  env = {**os.environ, "TURTLEBOT3_MODEL": "burger", "LDS_MODEL": "LDS-02", "BURGER_LIDAR": str(work / "burger" / "lidar")}
  env |= {"ROS_LOG_DIR": str(work / "ros"), "ROS_DOMAIN_ID": "30", "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"}
  env["RMW_IMPLEMENTATION"] = "rmw_cyclonedds_cpp" if variant == "ros2_tuned" else "rmw_fastrtps_cpp"
  todo = commands(variant, work, args)
  if variant.startswith("nervlynx"):
    env["NERVLYNX_CORE"] = "cpp" if variant == "nervlynx_tuned" else "python"  # what the installer gives until a release has wheels
    env.pop("PYTHONPATH", None)
    env.pop("LD_LIBRARY_PATH", None)
  else:
    env["LD_PRELOAD"] = str(args.tuned / "udev_lds02.so")
  # Linux charges a file's memory to whoever read it first. Empty the file cache, so that a setup
  # pays for its own libraries instead of finding them already loaded by an earlier run.
  os.sync()
  Path("/proc/sys/vm/drop_caches").write_text("3")
  group = cgroup(f"burger-{os.getpid()}-{time.monotonic_ns()}", cap_mb)
  robot_out = work / "burger.json"
  robot = subprocess.Popen([sys.executable, str(HERE / "fake_burger.py"), "--dir", str(work / "burger"), "--out", str(robot_out)], env={**os.environ, "PYTHONPATH": str(HERE.parents[1])})
  while not (work / "burger" / "lidar").exists():
    time.sleep(0.05)
  log = (work / "log.txt").open("w+")

  def enter() -> None:
    (group / "cgroup.procs").write_text(str(os.getpid()))

  started = time.monotonic()
  procs = [subprocess.Popen(cmd, env=env, cwd=work, stdout=log, stderr=subprocess.STDOUT, preexec_fn=enter, start_new_session=True) for cmd in todo]
  time.sleep(args.warmup_s)
  cpu0, t0 = stat(group, "cpu.stat")["usage_usec"], time.monotonic()
  pss: list[dict[str, float]] = []
  while time.monotonic() - t0 < args.seconds:
    time.sleep(min(2.0, args.seconds / 4))
    pss.append(pss_mb(group))
  cpu_pct = (stat(group, "cpu.stat")["usage_usec"] - cpu0) / (time.monotonic() - t0) / 1e4
  window = (t0 - started, time.monotonic() - started)
  exited = [cmd[0] for cmd, p in zip(todo, procs) if p.poll() is not None]
  events, peak = stat(group, "memory.events"), int((group / "memory.peak").read_text()) / 2**20
  anon = stat(group, "memory.stat")["anon"] / 2**20
  robot.send_signal(signal.SIGTERM)
  robot.wait(timeout=10)
  for p in procs:
    if p.poll() is None:
      os.killpg(p.pid, signal.SIGINT)
  time.sleep(1.5)
  (group / "cgroup.kill").write_text("1")
  for p in procs:
    p.wait(timeout=10)
  for _ in range(50):
    try:
      group.rmdir()
      break
    except OSError:
      time.sleep(0.1)
  seen = json.loads(robot_out.read_text())
  in_window = [c for c in seen["commands"] if window[0] <= c[0] <= window[1]]
  trials = [t for t in seen["trials"] if window[0] <= t["t"] <= window[1]]
  delivered = len(in_window) / (COMMAND_HZ * (window[1] - window[0]))
  first = next((c[0] for c in seen["commands"] if c[1] > 0), None)
  result: dict[str, object] = {
    "variant": variant, "cap_mb": cap_mb, "oom_kills": events["oom_kill"], "exited": exited,
    "delivered": round(delivered, 4), "trials": len(trials), "closest_m": min((t["gap_m"] for t in trials), default=None),
    "pss_mb": round(statistics.median(sum(p.values()) for p in pss), 2), "pss_by_program": pss[-1], "anon_mb": round(anon, 1), "peak_mb": round(peak, 1), "cpu_pct": round(cpu_pct, 2),
    "first_move_s": first,
  }
  result["passed"] = not events["oom_kill"] and not exited and delivered >= PASS_COMMANDS and bool(trials) and all(t["gap_m"] > 0 for t in trials)
  if not result["passed"]:
    log.flush()
    log.seek(0)
    result["log_tail"] = log.read()[-3000:]
  shutil.rmtree(work, ignore_errors=True)
  return result


def main() -> None:
  parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  parser.add_argument("--nervlynx-bin", type=Path, required=True, help="the bin folder of the virtualenv NervLynx is in")
  parser.add_argument("--tuned", type=Path, required=True, help="where ros2_tuned was built")
  parser.add_argument("--cap-mb", type=int, nargs="+", default=[1024, 512], help="0 means no cap")
  parser.add_argument("--only", nargs="+", choices=VARIANTS, default=list(VARIANTS))
  parser.add_argument("--repeats", type=int, default=5)
  parser.add_argument("--seconds", type=float, default=120.0)
  parser.add_argument("--warmup-s", type=float, default=15.0)
  parser.add_argument("--out", type=Path, required=True)
  args = parser.parse_args()
  runs = []
  for repeat in range(args.repeats):
    for cap in args.cap_mb:
      for variant in args.only:  # take turns, so a slow spell on the machine doesn't land on one of them
        result = run_once(variant, cap or None, args)
        runs.append(result)
        print(repeat + 1, json.dumps({k: v for k, v in result.items() if k != "log_tail"}), flush=True)
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(json.dumps({"machine": os.uname().machine, "seconds": args.seconds, "warmup_s": args.warmup_s, "runs": runs}, indent=1) + "\n")
  print("\n| Setup | Cap | Runs passed | Memory in use (PSS) | CPU, one core |\n| --- | ---: | ---: | ---: | ---: |")
  for cap in args.cap_mb:
    for variant in args.only:
      mine = [r for r in runs if r["variant"] == variant and r["cap_mb"] == (cap or None)]
      span = lambda key, unit: f"{statistics.median(r[key] for r in mine):.1f}{unit} ({min(r[key] for r in mine):.1f} to {max(r[key] for r in mine):.1f})"  # noqa: E731
      print(f"| {VARIANTS[variant]} | {f'{cap} MB' if cap else 'none'} | {sum(bool(r['passed']) for r in mine)} of {len(mine)} | {span('pss_mb', ' MB')} | {span('cpu_pct', '%')} |")


if __name__ == "__main__":
  sys.exit(main())
