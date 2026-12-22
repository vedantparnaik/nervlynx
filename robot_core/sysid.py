"""Measure how the real robot moves and fit the simulator to it (`nervlynx identify`).

A simulator that is too kind (no delay, no stiction, wheels that match) makes every
controller look good. This module drives the robot through short, bounded test moves and
fits the `skid_steer_sim` plant to what its sensors saw:

  stiction_duty     the duty a wheel at rest needs before it moves
  max_speed_mps     speed at full duty, once rolling
  time_constant_s   how quickly speed follows a duty change
  latency_s         dead time between a duty change and the first motion
  track_width_m     effective track width: how fast the robot really spins for a given
                    wheel-speed difference (skid-steer wheels slip, so it is wider than
                    the ruler says)
  side_balance      how much faster the right side runs than the left (drift)

Every move is a drive calibration test: raw duty, at most 3 s, never above the drive's
`max_speed`, and it ends at once on an e-stop or on any drive command. The probe drives
forward and back at the same duty in turn so the robot ends up near where it started.

Speed comes from `odom` (wheel odometry on the robot, the plant itself in `--sim`). Yaw
rate comes from an IMU's gyro when there is one; wheel odometry cannot see wheel slip, so
without an IMU the track width and side balance are left as they were.

The fit is checked by replaying the recorded duties through the fitted simulator and
through the one the project had before, and comparing both with what was measured.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Iterable

from robot_core.live import LiveNode, NodeContext, Output
from robot_core.runtime import RuntimeMessage

PLANT_PARAMS = ("max_speed_mps", "time_constant_s", "stiction_duty", "latency_s", "track_width_m", "side_balance")
SIM_DEFAULTS: dict[str, float] = {
  "max_speed_mps": 0.6,
  "time_constant_s": 0.15,
  "stiction_duty": 0.15,
  "latency_s": 0.0,
  "track_width_m": 0.25,
  "side_balance": 0.0,
}
# Plugins the probe keeps: what moves the robot, what measures it, and the safety pin.
KEEP_PLUGINS = {
  "skid_steer_drive",
  "skid_steer_sim",
  "wheel_odometry",
  "wheel_encoder",
  "esp32_link",
  "mpu6050_imu",
  "bno055_imu",
  "heartbeat",
}
MOVING_MPS = 0.02


@dataclass
class Move:
  kind: str  # "breakaway", "straight" or "spin"
  move: str  # a drive test move: forward, backward, left, right
  duty: float
  seconds: float
  rest_s: float = 1.2

  @property
  def label(self) -> str:
    return f"{self.kind} {self.move} {self.duty:.2f}"


@dataclass
class Record:
  move: Move
  started_s: float | None = None  # first drive.state with the test's duty applied
  ended_s: float | None = None
  duties: list[tuple[float, float, float]] = field(default_factory=list)  # (t, left, right)
  speed: list[tuple[float, float]] = field(default_factory=list)  # (t, m/s)
  yaw: list[tuple[float, float]] = field(default_factory=list)  # (t, deg/s)


def default_plan(max_duty: float, *, breakaway_steps: int = 10) -> list[Move]:
  """Breakaway ramp, three straight speeds there and back, then spins both ways."""
  top = max(0.2, min(1.0, max_duty))
  plan: list[Move] = []
  start, stop = 0.04, min(0.5, top)
  for i in range(breakaway_steps):
    duty = round(start + (stop - start) * i / max(1, breakaway_steps - 1), 3)
    plan.append(Move("breakaway", "forward" if i % 2 == 0 else "backward", duty, 0.7))
  for frac in (0.55, 0.775, 1.0):
    duty = round(top * frac, 3)
    plan.append(Move("straight", "forward", duty, 2.0))
    plan.append(Move("straight", "backward", duty, 2.0))
  for frac in (0.7, 1.0):
    duty = round(top * frac, 3)
    plan.append(Move("spin", "left", duty, 1.8))
    plan.append(Move("spin", "right", duty, 1.8))
  return plan


def plan_seconds(plan: Iterable[Move], settle_s: float = 1.0) -> float:
  return settle_s + sum(m.seconds + m.rest_s for m in plan) + 1.0


class PlantProbe(LiveNode):
  """Runs the test moves through the drive's calibration tests and records the response.

  It calls the drive node's `calibrate` directly from its own tick, on the executor
  thread, exactly as the dashboard's calibration wizard does through `call_node`.
  """

  def __init__(
    self,
    drive: LiveNode,
    plan: list[Move],
    *,
    state_topic: str = "drive.state",
    odom_topic: str = "odom",
    imu_topic: str | None = None,
    imu_axis: int = 2,
    settle_s: float = 1.0,
  ) -> None:
    self.drive = drive
    self.plan = list(plan)
    self.state_topic = state_topic
    self.odom_topic = odom_topic
    self.imu_topic = imu_topic
    self.imu_axis = imu_axis
    self.settle_s = settle_s
    self.input_topics = tuple(t for t in (state_topic, odom_topic, imu_topic) if t)
    self.records: list[Record] = []
    self.done = False
    self.aborted: str | None = None
    self._index = -1
    self._phase = "settle"
    self._phase_until_s = 0.0
    self._started = False
    self._skip_breakaway = False

  # -- recording --------------------------------------------------------------------

  def _current(self) -> Record | None:
    return self.records[-1] if self.records and self._phase in ("move", "rest") else None

  def on_message(self, msg: RuntimeMessage, ctx: NodeContext) -> Iterable[Output] | None:
    rec = self._current()
    if rec is None:
      return None
    t = ctx.now_ns / 1e9
    topic, p = msg.envelope.topic, msg.payload
    try:
      if topic == self.state_topic:
        left, right = float(p.get("left_applied", 0.0)), float(p.get("right_applied", 0.0))
        rec.duties.append((t, left, right))
        if rec.started_s is None and self._phase == "move" and (left or right):
          rec.started_s = t
      if topic == self.odom_topic:
        rec.speed.append((t, float(p["speed_mps"])))
        if self.imu_topic is None and "yaw_rate_dps" in p:
          rec.yaw.append((t, float(p["yaw_rate_dps"])))
      if self.imu_topic is not None and topic == self.imu_topic:
        rec.yaw.append((t, float(p["gyro_dps"][self.imu_axis])))
    except (KeyError, TypeError, ValueError, IndexError):
      pass
    return None

  # -- schedule ---------------------------------------------------------------------

  def tick(self, ctx: NodeContext) -> Iterable[Output] | None:
    if self.done:
      return None
    now = ctx.now_ns / 1e9
    if not self._started:
      self._started = True
      self._phase_until_s = now + self.settle_s
      return None
    if ctx.estop_engaged:
      self._abort("the e-stop engaged", ctx)
      return None
    if now < self._phase_until_s:
      if self._phase == "move" and self.drive.status().get("testing") is None and now < self._phase_until_s - 0.15:
        self._abort("the drive test stopped early (a drive command arrived, or the drive halted)", ctx)
      return None
    if self._phase == "move":
      rec = self.records[-1]
      rec.ended_s = now
      self._phase = "rest"
      self._phase_until_s = now + rec.move.rest_s
      if rec.move.kind == "breakaway" and _steady(rec.speed, rec.started_s, rec.ended_s) is not None:
        if abs(_steady(rec.speed, rec.started_s, rec.ended_s) or 0.0) > MOVING_MPS:
          self._skip_breakaway = True
      return None
    # settle or rest finished: start the next move
    self._index += 1
    while self._index < len(self.plan) and self._skip_breakaway and self.plan[self._index].kind == "breakaway":
      self._index += 1
    if self._index >= len(self.plan):
      self._phase = "idle"
      self.done = True
      return None
    move = self.plan[self._index]
    self.records.append(Record(move))
    try:
      self.drive.calibrate("test", {"move": move.move, "duty": move.duty, "seconds": move.seconds}, ctx)
    except ValueError as exc:
      self._abort(f"the drive refused a test move: {exc}", ctx)
      return None
    self._phase = "move"
    self._phase_until_s = now + move.seconds
    return None

  def _abort(self, reason: str, ctx: NodeContext) -> None:
    if self.done:
      return
    self.aborted = reason
    self.done = True
    self._phase = "idle"
    try:
      self.drive.calibrate("stop", {}, ctx)
    except ValueError:
      pass
    ctx.fault(f"identify: stopped, {reason}", severity="warning", kind="identify")

  def safe_stop(self, ctx: NodeContext) -> None:
    try:
      self.drive.calibrate("stop", {}, ctx)
    except ValueError:
      pass

  def status(self) -> dict[str, Any]:
    move = self.plan[self._index].label if 0 <= self._index < len(self.plan) and not self.done else None
    return {"move": move, "done": self.done, "aborted": self.aborted, "moves_recorded": len(self.records)}


# ---------------------------------------------------------------------------- fitting


def _window(series: list[tuple[float, float]], lo: float, hi: float) -> list[tuple[float, float]]:
  return [(t, v) for t, v in series if lo <= t <= hi]


def _steady(series: list[tuple[float, float]], start: float | None, end: float | None) -> float | None:
  """Mean over the last 40% of the move."""
  if start is None or end is None or end <= start:
    return None
  points = _window(series, start + 0.6 * (end - start), end)
  if not points:
    return None
  return sum(v for _, v in points) / len(points)


def _crossing(series: list[tuple[float, float]], start: float, end: float, level: float) -> float | None:
  """First time after `start` that |value| reaches `level` (interpolated), relative to start."""
  prev_t, prev_v = start, 0.0
  for t, v in _window(series, start, end):
    v = abs(v)
    if v >= level:
      if v == prev_v:
        return t - start
      return prev_t - start + (level - prev_v) * (t - prev_t) / (v - prev_v)
    prev_t, prev_v = t, v
  return None


def _median(values: list[float]) -> float | None:
  if not values:
    return None
  values = sorted(values)
  mid = len(values) // 2
  return values[mid] if len(values) % 2 else (values[mid - 1] + values[mid]) / 2


def _line(points: list[tuple[float, float]]) -> tuple[float, float] | None:
  """Least-squares y = a x + b."""
  if len(points) < 2:
    return None
  n = len(points)
  mx = sum(x for x, _ in points) / n
  my = sum(y for _, y in points) / n
  sxx = sum((x - mx) ** 2 for x, _ in points)
  if sxx <= 0:
    return None
  a = sum((x - mx) * (y - my) for x, y in points) / sxx
  return a, my - a * mx


def fit_plant(records: list[Record], *, have_yaw: bool, prior: dict[str, float] | None = None) -> dict[str, Any]:
  """Fit the plant parameters; returns {"params": {...}, "measured": [...], "notes": [...]}."""
  prior = {**SIM_DEFAULTS, **(prior or {})}
  notes: list[str] = []
  measured: list[dict[str, Any]] = []
  params: dict[str, float] = {}

  # Breakaway: the lowest duty that moved the robot from rest.
  still, moved = [], []
  for rec in records:
    if rec.move.kind != "breakaway":
      continue
    v = _steady(rec.speed, rec.started_s, rec.ended_s)
    if v is None:
      continue
    (moved if abs(v) > MOVING_MPS else still).append(rec.move.duty)
    measured.append({"move": rec.move.label, "speed_mps": round(v, 4)})
  if moved:
    first = min(moved)
    below = [d for d in still if d < first]
    params["stiction_duty"] = round((max(below) + first) / 2 if below else first, 3)
  else:
    notes.append("no breakaway move made the robot move; stiction is above the highest breakaway duty")

  # Straight moves: steady speed against duty, the step response's delay and time constant.
  points, delays, taus, balances = [], [], [], []
  straight = [r for r in records if r.move.kind == "straight" and r.started_s is not None and r.ended_s is not None]
  for rec in straight:
    v = _steady(rec.speed, rec.started_s, rec.ended_s)
    if v is None or abs(v) <= MOVING_MPS:
      continue
    points.append((rec.move.duty, abs(v)))
    t10 = _crossing(rec.speed, rec.started_s, rec.ended_s, 0.1 * abs(v))
    t63 = _crossing(rec.speed, rec.started_s, rec.ended_s, 0.632 * abs(v))
    entry: dict[str, Any] = {"move": rec.move.label, "speed_mps": round(v, 4)}
    if t10 is not None and t63 is not None and t63 > t10:
      tau = (t63 - t10) / (1.0 - math.log(1 / 0.9))
      taus.append(tau)
      delays.append(max(0.0, t10 - tau * math.log(1 / 0.9)))
      entry.update(t10_s=round(t10, 3), t63_s=round(t63, 3))
    if have_yaw:
      w = _steady(rec.yaw, rec.started_s, rec.ended_s)
      if w is not None:
        entry["yaw_rate_dps"] = round(w, 3)
        balances.append((math.radians(w), v))
    measured.append(entry)
  fit = _line(points)
  rolling = None
  if fit is not None and fit[0] > 0:
    a, b = fit
    rolling = min(0.9, max(0.0, -b / a))
    params["max_speed_mps"] = round(a * (1.0 - rolling), 4)
    if "stiction_duty" not in params:
      params["stiction_duty"] = round(min(0.95, 2 * rolling), 3)
  else:
    notes.append("too few straight moves moved the robot to fit speed against duty")
  if taus:
    params["time_constant_s"] = round(max(0.01, _median(taus) or 0.0), 3)
  if delays:
    params["latency_s"] = round(min(1.0, _median(delays) or 0.0), 3)

  # Spins: effective track width from the wheel speed the fit predicts and the yaw seen.
  if have_yaw and "max_speed_mps" in params:
    vmax, roll = params["max_speed_mps"], rolling or 0.0
    widths = []
    for rec in records:
      if rec.move.kind != "spin" or rec.started_s is None:
        continue
      w = _steady(rec.yaw, rec.started_s, rec.ended_s)
      if w is None or abs(w) < 1.0:
        continue
      side = vmax * max(0.0, rec.move.duty - roll) / (1.0 - roll)
      widths.append(2 * side / abs(math.radians(w)))
      measured.append({"move": rec.move.label, "yaw_rate_dps": round(w, 3)})
    if widths:
      params["track_width_m"] = round(_median(widths) or 0.0, 4)
      track = params["track_width_m"]
      if balances:
        params["side_balance"] = round(max(-0.45, min(0.45, _median([wr * track / (2 * v) for wr, v in balances]) or 0.0)), 4)
  elif not have_yaw:
    notes.append("no yaw-rate source (an IMU); track width and side balance were not measured")

  return {"params": params, "measured": measured, "notes": notes, "prior": {k: prior[k] for k in PLANT_PARAMS}}


# ---------------------------------------------------------------------------- replay check


class _Msg:
  def __init__(self, payload: dict[str, Any]) -> None:
    self.payload = payload


class _Ctx:
  rate_hz = None

  def __init__(self) -> None:
    self.now_ns = 0

  def fault(self, *_args: Any, **_kwargs: Any) -> None:
    return None


def replay_error(records: list[Record], params: dict[str, float], *, have_yaw: bool) -> dict[str, float | None]:
  """RMS speed (m/s) and yaw-rate (deg/s) error of the simulator with `params` against what
  was measured, replaying the recorded duties through the real `SkidSteerSim` code."""
  from robot_core.sim import SkidSteerSim

  sq_v = sq_w = 0.0
  n_v = n_w = 0
  step_ns = 5_000_000
  for rec in records:
    if rec.started_s is None or rec.ended_s is None or not rec.duties:
      continue
    sim = SkidSteerSim(**{k: params[k] for k in PLANT_PARAMS})
    ctx = _Ctx()
    t0 = rec.started_s - 0.05
    end = rec.ended_s + 0.3
    duties = sorted(rec.duties)
    speeds = sorted(_window(rec.speed, rec.started_s, end))
    yaws = sorted(_window(rec.yaw, rec.started_s, end)) if have_yaw else []
    di = si = yi = 0
    t = t0
    while t <= end:
      ctx.now_ns = int(t * 1e9)
      while di < len(duties) and duties[di][0] <= t:
        sim.on_message(_Msg({"left_applied": duties[di][1], "right_applied": duties[di][2]}), ctx)  # type: ignore[arg-type]
        di += 1
      sim.tick(ctx)  # type: ignore[arg-type]
      speed, yaw = sim.body_velocity()
      while si < len(speeds) and speeds[si][0] <= t:
        sq_v += (speeds[si][1] - speed) ** 2
        n_v += 1
        si += 1
      while yi < len(yaws) and yaws[yi][0] <= t:
        sq_w += (yaws[yi][1] - yaw) ** 2
        n_w += 1
        yi += 1
      t += step_ns / 1e9
  return {
    "speed_rms_mps": round(math.sqrt(sq_v / n_v), 4) if n_v else None,
    "yaw_rms_dps": round(math.sqrt(sq_w / n_w), 3) if n_w else None,
  }


def render_report(result: dict[str, Any]) -> str:
  lines = ["# NervLynx plant identification", ""]
  if result.get("aborted"):
    lines += [f"**Stopped early:** {result['aborted']}", ""]
  lines += ["| parameter | before | measured |", "| --- | ---: | ---: |"]
  prior, params = result["prior"], result["params"]
  for key in PLANT_PARAMS:
    lines.append(f"| {key} | {prior.get(key)} | {params.get(key, '(not measured)')} |")
  before, after = result.get("error_before") or {}, result.get("error_after") or {}
  lines += ["", "How far the simulator is from the real robot, replaying the same duties:", ""]
  lines += ["| | speed RMS (m/s) | yaw-rate RMS (deg/s) |", "| --- | ---: | ---: |"]
  lines.append(f"| simulator before | {before.get('speed_rms_mps')} | {before.get('yaw_rms_dps')} |")
  lines.append(f"| simulator after | {after.get('speed_rms_mps')} | {after.get('yaw_rms_dps')} |")
  if result.get("notes"):
    lines += [""] + [f"- {note}" for note in result["notes"]]
  lines += ["", "## Moves", "", "| move | steady speed (m/s) | yaw rate (deg/s) |", "| --- | ---: | ---: |"]
  for m in result.get("measured", []):
    lines.append(f"| {m['move']} | {m.get('speed_mps', '')} | {m.get('yaw_rate_dps', '')} |")
  return "\n".join(lines) + "\n"


# ---------------------------------------------------------------------------- session


@dataclass
class IdentifyOptions:
  sim: bool = False
  drive: str | None = None
  odom_topic: str = "odom"
  imu_topic: str | None = None
  imu_axis: int = 2
  duty_scale: float = 1.0
  save: bool = True
  run_dir: Any = None
  yaw_from_odom: bool = False  # odom that sees wheel slip (a tracker, SLAM, or the simulator)
  sim_time: bool = False  # simulated clock in robot mode (tests, with a stand-in plant)


def _node_name(spec: dict[str, Any]) -> str:
  return str(spec.get("name") or spec.get("plugin"))


def identify_project(config: Any, opts: IdentifyOptions, echo: Any) -> tuple[int, dict[str, Any] | None]:
  """Run the probe on the project at `config` and fit the plant; returns (exit code, result)."""
  import json
  import time
  from pathlib import Path

  import yaml

  from robot_core.live_config import build_live_runtime, select_mode, validate_live_config
  from robot_core.project import load_project
  from robot_core.runtime import SimulatedClock

  config = Path(config)
  mode = "sim" if opts.sim else "robot"
  backend = "mock" if opts.sim else None
  try:
    cfg, reg, problems = load_project(config)
  except (OSError, ValueError, yaml.YAMLError) as exc:
    echo(f"{config}: config_error: {exc}")
    return 1, None
  if problems:
    for problem in problems:
      echo(f"{config}: config_error: {problem}")
    return 1, None
  cfg = select_mode(cfg, mode)
  nodes = [n for n in cfg.get("nodes") or [] if isinstance(n, dict)]
  drives = [n for n in nodes if n.get("plugin") == "skid_steer_drive" and (opts.drive is None or _node_name(n) == opts.drive)]
  if len(drives) != 1:
    echo("config_error: identify needs exactly one skid_steer_drive node (pick one with --drive NAME)")
    return 1, None
  every = [n for n in (load_project(config)[0].get("nodes") or []) if isinstance(n, dict) and n.get("plugin") == "skid_steer_sim"]
  # The simulator to fit: the one that runs in `nervlynx sim`.
  sims_all = [n for n in every if n.get("only") == "sim"] or [n for n in every if n.get("only") is None]
  kept = [n for n in nodes if n.get("plugin") in KEEP_PLUGINS]
  for n in kept:
    if n.get("plugin") == "skid_steer_sim":
      # Odometry at the full tick rate gives the step responses their detail.
      params = {k: v for k, v in (n.get("params") or {}).items() if k not in ("range_sensors", "line_sensors", "lidar", "cameras")}
      params["odom_every_n_ticks"] = 1
      n["params"] = params
  cfg = {k: v for k, v in cfg.items() if k not in ("devices", "mesh")}
  cfg["nodes"] = kept
  issues = validate_live_config(cfg, reg, backend_override=backend, mode=mode)
  if issues:
    for issue in issues:
      echo(f"{config}: config_error: {issue}")
    return 1, None
  clock = SimulatedClock() if opts.sim or opts.sim_time else None
  runtime = build_live_runtime(cfg, reg, clock=clock, backend_override=backend, mode=mode)
  drive_name = _node_name(drives[0])
  drive = runtime.nodes[drive_name]
  have_odom = any(
    n.get("plugin") in ("wheel_odometry", "skid_steer_sim") and (n.get("params") or {}).get("odom_topic", "odom") == opts.odom_topic for n in kept
  )
  if not have_odom:
    echo(f"config_error: nothing publishes {opts.odom_topic!r}; identify needs wheel_odometry (encoders) on the robot to measure speed")
    return 1, None
  imu_topic = opts.imu_topic
  if imu_topic is None and not opts.sim and not opts.yaw_from_odom:
    imus = [n for n in kept if n.get("plugin") in ("mpu6050_imu", "bno055_imu")]
    if imus:
      imu_topic = (imus[0].get("params") or {}).get("topic", "imu")
  plan = default_plan(float(getattr(drive, "max_speed", 1.0)) * opts.duty_scale)
  probe = PlantProbe(
    drive,
    plan,
    state_topic=getattr(drive, "state_topic", "drive.state"),
    odom_topic=opts.odom_topic,
    imu_topic=imu_topic,
    imu_axis=opts.imu_axis,
  )
  runtime.add_node("identify", probe, rate_hz=50)
  have_yaw = opts.sim or opts.yaw_from_odom or imu_topic is not None
  total_s = plan_seconds(plan)
  echo(f"identify_started mode={mode} drive={drive_name} moves={len(plan)} up_to_s={total_s:.0f} yaw={'imu ' + imu_topic if imu_topic else 'odom' if have_yaw else 'none'}")
  try:
    # Real clock or simulated, run until the probe has finished its moves.
    runtime.run(duration_s=total_s + 5, stop_event=_Done(probe))  # type: ignore[arg-type]
  except KeyboardInterrupt:
    runtime.request_estop("identify interrupted")
    runtime.shutdown()
    probe.aborted = probe.aborted or "interrupted"
  prior = dict(SIM_DEFAULTS)
  if sims_all:
    prior.update({k: float(v) for k, v in (sims_all[0].get("params") or {}).items() if k in PLANT_PARAMS})
  result = fit_plant(probe.records, have_yaw=have_yaw, prior=prior)
  result["aborted"] = probe.aborted
  result["mode"] = mode
  fitted = {**result["prior"], **result["params"]}
  result["error_before"] = replay_error(probe.records, result["prior"], have_yaw=have_yaw)
  result["error_after"] = replay_error(probe.records, fitted, have_yaw=have_yaw)
  out_dir = Path(opts.run_dir) if opts.run_dir else Path("logs/identify") / time.strftime("%Y%m%d-%H%M%S")
  out_dir.mkdir(parents=True, exist_ok=True)
  raw = [
    {"move": r.move.label, "started_s": r.started_s, "ended_s": r.ended_s, "duties": r.duties, "speed": r.speed, "yaw": r.yaw}
    for r in probe.records
  ]
  (out_dir / "identify.json").write_text(json.dumps({**result, "records": raw}, indent=1) + "\n", encoding="utf-8")
  report = render_report(result)
  (out_dir / "identify.md").write_text(report, encoding="utf-8")
  echo(report)
  if probe.aborted:
    echo(f"identify_stopped reason={probe.aborted!r} report={out_dir / 'identify.md'}")
    return 1, result
  if not result["params"]:
    echo(f"identify_failed: nothing could be fitted; report={out_dir / 'identify.md'}")
    return 1, result
  if opts.save and opts.sim:
    echo("not saved: --sim measures the simulator itself (use it to check the fit)")
  elif opts.save:
    if not sims_all:
      echo("not saved: the project has no skid_steer_sim node; add one with these params to simulate this robot")
    else:
      from robot_core.overlay import write_calibration

      path = write_calibration(config, {_node_name(sims_all[0]): {"params": result["params"]}})
      echo(f"saved the measured plant to {path.name} for node {_node_name(sims_all[0])!r}; `nervlynx sim` now drives like this robot")
  echo(f"identify_done report={out_dir / 'identify.md'}")
  return 0, result


class _Done:
  """Stands in for the stop event `LiveRuntime.run` checks every step."""

  def __init__(self, probe: PlantProbe) -> None:
    self.probe = probe

  def is_set(self) -> bool:
    return self.probe.done
