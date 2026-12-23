"""`nervlynx bringup`: check every wired part of the robot, one by one, and write a report.

`nervlynx doctor` checks the board (Python, GPIO, I2C, camera, power). Bring-up checks
the parts the project's robot.yaml says are wired to it, on the robot itself:

  1. set up     each hardware node opens its pins, bus, or port (a failing part is
                reported and left out, so the rest still get checked)
  2. listen     with the motors idle, every sensor publishes, at a sensible rate, with
                readings that make sense at rest (an IMU feels about 1 g and no spin, a
                range sensor is not stuck)
  3. e-stop     the e-stop holds every motor at zero and stops the heartbeat pin
  4. motors     (with --motors) each motor turns briefly on its own; wheel encoders, or
                the person watching, confirm it turned and which way

Behaviour nodes (your nodes/*.py, the simulator, agents, bridges) are not started, so
nothing but the bring-up itself moves the robot. Parts on mock pins are reported as
warnings: they were not really tested.
"""

from __future__ import annotations

import json
import math
import threading
import time
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any, Callable

PASS, WARN, FAIL, SKIP = "pass", "warn", "fail", "skip"
_ORDER = {FAIL: 0, WARN: 1, PASS: 2, SKIP: 3}
_TAGS = {PASS: "PASS", WARN: "WARN", FAIL: "FAIL", SKIP: "skip"}
HARDWARE_PLUGINS = {
  "skid_steer_drive",
  "hcsr04_range",
  "mpu6050_imu",
  "vl53l0x_range",
  "ir_line_sensors",
  "bno055_imu",
  "wheel_encoder",
  "camera",
  "esp32_link",
  "opencr",
  "pca9685_servos",
  "gps_nmea",
  "lidar",
  "wheel_odometry",
  "heartbeat",
}
SENSORS = {"hcsr04_range", "vl53l0x_range", "ir_line_sensors", "mpu6050_imu", "bno055_imu", "wheel_encoder", "gps_nmea", "lidar", "camera", "esp32_link", "opencr"}
GRAVITY = 9.80665


@dataclass
class PartResult:
  node: str
  plugin: str
  stage: str
  status: str
  summary: str
  fix: str | None = None

  def to_dict(self) -> dict[str, Any]:
    return asdict(self)


@dataclass
class BringupOptions:
  listen_s: float = 3.0
  motors: bool = False
  motor_duty: float = 0.35
  motor_s: float = 1.0
  device: str | None = None
  run_dir: Any = None


@dataclass
class _Seen:
  count: int = 0
  first_s: float | None = None
  last_s: float | None = None
  payloads: list[dict[str, Any]] = field(default_factory=list)


def _name(spec: dict[str, Any]) -> str:
  return str(spec.get("name") or spec.get("plugin"))


def _mean(values: list[float]) -> float:
  return sum(values) / len(values) if values else 0.0


# ---------------------------------------------------------------------------- listen checks


def check_listen(name: str, plugin: str, seen: _Seen, status: dict[str, Any], listen_s: float) -> PartResult:
  """What a part published while the robot stood still."""
  r = lambda st, summary, fix=None: PartResult(name, plugin, "listen", st, summary, fix)  # noqa: E731
  rate = seen.count / listen_s if listen_s > 0 else 0.0
  if plugin == "camera":
    frames = int(status.get("frames") or 0)
    if frames == 0:
      return r(FAIL, "no camera frames", "check the ribbon cable or USB, and `nervlynx doctor` for the camera")
    return r(PASS, f"{frames} frames, {status.get('fps')} fps, {status.get('size')}")
  if plugin == "esp32_link":
    if not status.get("connected"):
      return r(FAIL, f"no answer from the board on {status.get('port')}", "check the USB cable, the port, and that the Link firmware is flashed")
    return r(PASS, f"connected, firmware {status.get('firmware')}, {status.get('rx')} lines received")
  if plugin == "opencr":
    if not status.get("connected"):
      return r(FAIL, f"no answer from the board on {status.get('port')}", "check the OpenCR's power switch, the USB cable, and the port")
    if not status.get("motors_ok"):
      return r(FAIL, "the board can't reach its wheel motors", "check the motor cables and that the battery is charged")
    volts = (status.get("battery") or {}).get("voltage_v")
    return r(PASS, f"connected, battery {volts} V, {status.get('states')} readings")
  if plugin == "gps_nmea":
    if not status.get("sentences"):
      return r(FAIL, f"no NMEA sentences on {status.get('port')}", "check TX/RX are crossed, the baud rate, and the serial port is enabled")
    if not status.get("fix"):
      return r(WARN, f"{status.get('sentences')} sentences, no fix yet ({status.get('sats')} satellites)", "take it outside with a view of the sky; a first fix can take minutes")
    return r(PASS, f"fix with {status.get('sats')} satellites")
  if plugin in SENSORS and seen.count == 0:
    return r(FAIL, f"published nothing in {listen_s:g} s", "check the wiring and the pins or address in robot.yaml")
  if plugin in ("hcsr04_range", "vl53l0x_range"):
    readings = [float(p["distance_m"]) for p in seen.payloads if isinstance(p.get("distance_m"), (int, float))]
    max_range = float(seen.payloads[-1].get("max_range_m") or 0.0) if seen.payloads else 0.0
    if not readings:
      return r(FAIL, "readings had no distance_m")
    lo, hi = min(readings), max(readings)
    if lo < 0 or (max_range and hi > max_range + 1e-6):
      return r(FAIL, f"readings {lo:.3f}..{hi:.3f} m are outside 0..{max_range:g} m")
    if max_range and lo >= max_range - 1e-6:
      return r(WARN, f"{rate:.0f} Hz, always at max range ({max_range:g} m)", "put something 30 cm in front of it: if it still reads max range, the echo or bus is not wired")
    return r(PASS, f"{rate:.0f} Hz, {lo:.3f}..{hi:.3f} m")
  if plugin == "ir_line_sensors":
    on_line = status.get("on_line") or {}
    summary = ", ".join(f"{sensor} {'on the line' if on else 'off the line'}" for sensor, on in on_line.items())
    if on_line and all(on_line.values()):
      return r(WARN, summary, "if the sensors are over bare floor, their outputs are the other way round: flip invert in robot.yaml")
    return r(PASS, summary)
  if plugin in ("mpu6050_imu", "bno055_imu"):
    accels = [p["accel_mps2"] for p in seen.payloads if isinstance(p.get("accel_mps2"), list) and len(p["accel_mps2"]) == 3]
    gyros = [p["gyro_dps"] for p in seen.payloads if isinstance(p.get("gyro_dps"), list) and len(p["gyro_dps"]) == 3]
    if not accels:
      return r(FAIL, "readings had no accel_mps2")
    g = _mean([math.sqrt(sum(float(v) ** 2 for v in a)) for a in accels])
    spin = max((abs(_mean([float(w[i]) for w in gyros])) for i in range(3)), default=0.0)
    if abs(g - GRAVITY) > 2.0:
      return r(FAIL, f"feels {g:.2f} m/s² at rest, expected about {GRAVITY:.1f}", "check the I2C address and wiring; a reading near 0 means the chip is not answering")
    if spin > 5.0:
      return r(WARN, f"{rate:.0f} Hz, 1 g ok, but reads {spin:.1f} deg/s of spin at rest", "keep the robot still while it starts (gyro bias is measured then)")
    return r(PASS, f"{rate:.0f} Hz, {g:.2f} m/s², gyro {spin:.2f} deg/s at rest")
  if plugin == "lidar":
    points = [int(p.get("points") or 0) for p in seen.payloads]
    if not points or max(points) == 0:
      return r(FAIL, f"{seen.count} scans with no points", "check the motor spins and the serial port and model in robot.yaml")
    return r(PASS, f"{status.get('scans')} scans, up to {max(points)} points each")
  if plugin == "wheel_encoder":
    return r(PASS, f"{rate:.0f} Hz")
  if plugin == "heartbeat":
    if not status.get("toggling"):
      return r(FAIL, f"pin {status.get('pin')} is not toggling while the robot may move", "a motor cut-off wired to this pin would keep the motors off")
    return r(PASS, f"pin {status.get('pin')} toggling at {status.get('frequency_hz')} Hz, {status.get('rising_edges')} edges")
  return r(PASS, "set up and running" + (f", {rate:.0f} Hz" if seen.count else ""))


# ---------------------------------------------------------------------------- session


def bringup_project(
  config: Any,
  opts: BringupOptions,
  echo: Callable[[str], Any],
  ask: Callable[[str], bool | None] | None = None,
) -> tuple[int, list[PartResult]]:
  """Run the bring-up on the project at `config`; `ask` asks the person a yes/no question
  (None: they could not tell). Returns (exit code, results)."""
  import yaml

  from robot_core.live import LiveRuntimeError
  from robot_core.live_config import build_live_runtime, select_mode, validate_live_config
  from robot_core.project import load_project

  config = Path(config)
  try:
    cfg, reg, problems = load_project(config)
  except (OSError, ValueError, yaml.YAMLError) as exc:
    echo(f"{config}: config_error: {exc}")
    return 1, []
  if problems:
    for problem in problems:
      echo(f"{config}: config_error: {problem}")
    return 1, []
  cfg = select_mode(cfg, "robot")
  specs = [n for n in cfg.get("nodes") or [] if isinstance(n, dict) and n.get("plugin") in HARDWARE_PLUGINS]
  if not specs:
    echo("config_error: robot.yaml lists no hardware nodes to check")
    return 1, []
  results: list[PartResult] = []
  base = {k: v for k, v in cfg.items() if k not in ("devices", "mesh")}

  # 1. set up: start everything; leave out (and report) any part that fails, and retry.
  runtime = None
  kept = list(specs)
  while kept:
    trial = {**base, "nodes": kept}
    issues = validate_live_config(trial, reg, mode="robot")
    if issues:
      for issue in issues:
        echo(f"{config}: config_error: {issue}")
      return 1, results
    candidate = build_live_runtime(trial, reg, mode="robot")
    try:
      candidate.start()
    except LiveRuntimeError as exc:
      failed = next((e.node for e in candidate.fault_events if e.kind == "setup_failed"), None)
      spec = next((s for s in kept if _name(s) == failed), None)
      if spec is None:
        echo(f"bringup_error: {exc}")
        return 1, results
      cause = str(exc).split(": ", 1)[-1]
      results.append(PartResult(_name(spec), str(spec["plugin"]), "set up", FAIL, cause, "fix this part (wiring, pins, address, or a missing package) and run bring-up again"))
      kept = [s for s in kept if s is not spec]
      continue
    runtime = candidate
    break
  if runtime is None:
    return _finish(config, opts, results, echo)
  for spec in kept:
    status = runtime.nodes[_name(spec)].status()  # the executor is not running yet
    if status.get("backend") == "mock":
      results.append(PartResult(_name(spec), str(spec["plugin"]), "set up", WARN, "running on mock pins: the real part was not tested", "run bring-up on the robot, with hardware.backend: auto"))
    else:
      results.append(PartResult(_name(spec), str(spec["plugin"]), "set up", PASS, "opened"))

  seen: dict[str, _Seen] = {_name(s): _Seen() for s in kept}

  def listener(msg: Any) -> None:
    item = seen.get(msg.envelope.source)
    if item is None:
      return
    t = time.monotonic()
    item.count += 1
    item.first_s = item.first_s if item.first_s is not None else t
    item.last_s = t
    if len(item.payloads) < 400:
      item.payloads.append(dict(msg.payload))

  runtime.add_message_listener(listener)
  stop = threading.Event()
  worker = threading.Thread(target=lambda: runtime.run(stop_event=stop), name="nervlynx-bringup", daemon=True)
  worker.start()
  try:
    # 2. listen
    echo(f"listening to {len(kept)} parts for {opts.listen_s:g} s; keep the robot still")
    time.sleep(opts.listen_s)
    for spec in kept:
      name, plugin = _name(spec), str(spec["plugin"])
      if plugin in ("skid_steer_drive", "pca9685_servos", "wheel_odometry"):
        continue
      results.append(check_listen(name, plugin, seen[name], _status(runtime, name), opts.listen_s))
    for event in runtime.fault_events:
      if event.kind == "node_error" and event.node in seen:
        results.append(PartResult(event.node, _plugin(kept, event.node), "listen", FAIL, event.message))

    drives = [_name(s) for s in kept if s["plugin"] == "skid_steer_drive"]
    beats = [_name(s) for s in kept if s["plugin"] == "heartbeat"]
    # 4. motors (before the e-stop check, which leaves the e-stop latched)
    if opts.motors:
      for drive in drives:
        results.extend(_check_motors(runtime, drive, kept, seen, opts, echo, ask))
    # 3. e-stop
    if drives or beats:
      runtime.request_estop("bring-up e-stop check", source="bringup")
      time.sleep(0.5)
      for drive in drives:
        st = _status(runtime, drive)
        moving = {m: d for m, d in (st.get("motors") or {}).items() if d}
        applied = st.get("applied") or {}
        if moving or any(applied.values()):
          results.append(PartResult(drive, "skid_steer_drive", "e-stop", FAIL, f"motors not at zero with the e-stop engaged: {moving or applied}"))
        else:
          results.append(PartResult(drive, "skid_steer_drive", "e-stop", PASS, "every motor held at zero"))
      for beat in beats:
        st = _status(runtime, beat)
        if st.get("toggling"):
          results.append(PartResult(beat, "heartbeat", "e-stop", FAIL, "the heartbeat kept toggling with the e-stop engaged", "a motor cut-off would not cut the motors"))
        else:
          results.append(PartResult(beat, "heartbeat", "e-stop", PASS, f"pin {st.get('pin')} stopped toggling"))
    if drives and not opts.motors:
      for drive in drives:
        results.append(PartResult(drive, "skid_steer_drive", "motors", SKIP, "motors not turned (run with --motors, wheels off the ground)"))
  finally:
    stop.set()
    runtime.stop()
    worker.join(timeout=5.0)
  return _finish(config, opts, results, echo)


def _status(runtime: Any, name: str) -> dict[str, Any]:
  """A node's status, read on the executor thread while bring-up runs it."""
  try:
    return runtime.call_node(name, lambda node, ctx: node.status())
  except Exception:  # noqa: BLE001 - a status that fails is reported as empty
    return {}


def _plugin(specs: list[dict[str, Any]], name: str) -> str:
  return next((str(s["plugin"]) for s in specs if _name(s) == name), "?")


def _check_motors(runtime: Any, drive: str, kept: list[dict[str, Any]], seen: dict[str, _Seen], opts: BringupOptions, echo: Any, ask: Any) -> list[PartResult]:
  out: list[PartResult] = []
  described = runtime.call_node(drive, lambda node, ctx: node.calibrate("describe", {}, ctx))
  all_encoders = [s for s in kept if s["plugin"] == "wheel_encoder"]
  links = [_name(s) for s in kept if s["plugin"] == "esp32_link"]
  for side, motors in (described.get("sides") or {}).items():
    for motor in motors:
      mname = motor["name"]
      # An encoder on this side, when the config says which side each one is on.
      mine = [_name(e) for e in all_encoders if side in (str((e.get("params") or {}).get("name", "")), _name(e)) or side in _name(e)]
      encoders = mine or [_name(e) for e in all_encoders]
      before = {e: _ticks(seen[e]) for e in encoders} | {lk: _link_ticks(_status(runtime, lk), side) for lk in links}
      echo(f"turning motor {mname} ({side}) forward at {opts.motor_duty:.2f} for {opts.motor_s:g} s")
      try:
        runtime.call_node(drive, lambda node, ctx, m=mname: node.calibrate("spin", {"motor": m, "duty": opts.motor_duty, "seconds": opts.motor_s}, ctx))
      except ValueError as exc:
        out.append(PartResult(drive, "skid_steer_drive", f"motor {mname}", FAIL, str(exc)))
        continue
      time.sleep(opts.motor_s + 0.3)
      after = {e: _ticks(seen[e]) for e in encoders} | {lk: _link_ticks(_status(runtime, lk), side) for lk in links}
      moved = {k: (after[k] or 0) - (before[k] or 0) for k in after if after[k] is not None and before[k] is not None}
      label = f"motor {mname}"
      if moved:
        best = max(moved, key=lambda k: abs(moved[k]))
        delta = moved[best]
        if delta == 0:
          out.append(PartResult(drive, "skid_steer_drive", label, FAIL, "no encoder moved", "check the motor's power and driver wiring, then the encoder's"))
        elif delta < 0:
          out.append(PartResult(drive, "skid_steer_drive", label, WARN, f"{best} counted {delta} (backwards)", "invert this motor in the dashboard's Calibrate section"))
        else:
          out.append(PartResult(drive, "skid_steer_drive", label, PASS, f"{best} counted +{delta}"))
      elif ask is not None:
        answer = ask(f"Did motor {mname} ({side}) turn its wheel forward?")
        if answer is None:
          out.append(PartResult(drive, "skid_steer_drive", label, SKIP, "not confirmed"))
        elif answer:
          out.append(PartResult(drive, "skid_steer_drive", label, PASS, "turned forward (seen by the operator)"))
        else:
          out.append(PartResult(drive, "skid_steer_drive", label, FAIL, "did not turn forward (seen by the operator)", "if it turned backwards, invert it in Calibrate; if not at all, check its power and driver"))
      else:
        out.append(PartResult(drive, "skid_steer_drive", label, SKIP, "turned, but nothing could confirm it (no encoders, no one asked)"))
  return out


def _ticks(seen: _Seen) -> float | None:
  for p in reversed(seen.payloads):
    if isinstance(p.get("ticks"), (int, float)):
      return float(p["ticks"])
  return None


def _link_ticks(status: dict[str, Any], side: str) -> float | None:
  enc = status.get("encoders")
  if isinstance(enc, dict) and isinstance(enc.get(f"{side}_ticks"), (int, float)):
    return float(enc[f"{side}_ticks"])
  return None


def render_report(results: list[PartResult]) -> str:
  counts = {s: sum(1 for r in results if r.status == s) for s in (PASS, WARN, FAIL, SKIP)}
  lines = [
    "# NervLynx bring-up",
    "",
    f"{counts[PASS]} passed, {counts[WARN]} warnings, {counts[FAIL]} failed, {counts[SKIP]} skipped",
    "",
    "| result | part | check | what was seen | fix |",
    "| --- | --- | --- | --- | --- |",
  ]
  for r in sorted(results, key=lambda r: (_ORDER[r.status], r.node)):
    lines.append(f"| {_TAGS[r.status]} | {r.node} ({r.plugin}) | {r.stage} | {r.summary} | {r.fix or ''} |")
  return "\n".join(lines) + "\n"


def _finish(config: Path, opts: BringupOptions, results: list[PartResult], echo: Any) -> tuple[int, list[PartResult]]:
  out_dir = Path(opts.run_dir) if opts.run_dir else Path("logs/bringup") / time.strftime("%Y%m%d-%H%M%S")
  out_dir.mkdir(parents=True, exist_ok=True)
  report = render_report(results)
  (out_dir / "bringup.md").write_text(report, encoding="utf-8")
  (out_dir / "bringup.json").write_text(json.dumps([r.to_dict() for r in results], indent=2) + "\n", encoding="utf-8")
  echo(report)
  failed = any(r.status == FAIL for r in results)
  echo(f"bringup_{'fail' if failed else 'done'} report={out_dir / 'bringup.md'}")
  return (1 if failed else 0), results
