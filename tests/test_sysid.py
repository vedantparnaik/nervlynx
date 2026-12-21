from pathlib import Path

import pytest
import yaml

from robot_core.live import LiveRuntime
from robot_core.runtime import SimulatedClock
from robot_core.sim import SkidSteerSim
from robot_core.sysid import SIM_DEFAULTS, IdentifyOptions, default_plan, fit_plant, identify_project, replay_error

TRUTH = {
  "max_speed_mps": 0.45,
  "time_constant_s": 0.25,
  "stiction_duty": 0.22,
  "latency_s": 0.08,
  "track_width_m": 0.31,
  "side_balance": 0.04,
}

DRIVE = {
  "name": "drive",
  "plugin": "skid_steer_drive",
  "rate_hz": 50,
  "critical": True,
  "params": {"driver": "l298n", "max_speed": 0.6, "deadman_s": 0.3, "left": [{"name": "left", "in1": 5, "in2": 6, "en": 12}], "right": [{"name": "right", "in1": 20, "in2": 21, "en": 13}]},
}


def project(tmp_path: Path, *, robot_plant: dict | None, sim_params: dict | None = None, extra_nodes: list | None = None) -> Path:
  nodes = [{"plugin": "scripted_drive", "params": {"steps": [{"linear": 0.5, "angular": 0.0, "duration_s": 5.0}]}}, DRIVE]
  if robot_plant is not None:
    # The "real robot" in these tests: a plant with known, unkind parameters.
    nodes.append({"name": "real", "plugin": "skid_steer_sim", "only": "robot", "rate_hz": 50, "params": {**robot_plant, "odom_every_n_ticks": 1}})
  nodes.append({"name": "sim", "plugin": "skid_steer_sim", "only": "sim", "rate_hz": 50, "params": sim_params or {}})
  nodes += extra_nodes or []
  config = tmp_path / "robot.yaml"
  config.write_text(yaml.safe_dump({"name": "probe", "hardware": {"backend": "mock"}, "nodes": nodes}, sort_keys=False), encoding="utf-8")
  return config


def close(measured: dict, truth: dict) -> None:
  assert measured["max_speed_mps"] == pytest.approx(truth["max_speed_mps"], rel=0.05)
  assert measured["time_constant_s"] == pytest.approx(truth["time_constant_s"], rel=0.15)
  assert measured["stiction_duty"] == pytest.approx(truth["stiction_duty"], abs=0.03)
  assert measured["latency_s"] == pytest.approx(truth["latency_s"], abs=0.03)
  assert measured["track_width_m"] == pytest.approx(truth["track_width_m"], rel=0.05)
  assert measured["side_balance"] == pytest.approx(truth["side_balance"], abs=0.01)


def test_identify_measures_a_robot_and_saves_its_plant_for_the_simulator(tmp_path: Path) -> None:
  config = project(tmp_path, robot_plant=TRUTH)
  lines: list[str] = []
  opts = IdentifyOptions(sim_time=True, yaw_from_odom=True, run_dir=tmp_path / "out")
  code, result = identify_project(config, opts, lines.append)
  assert code == 0, "\n".join(lines)
  assert result is not None and result["aborted"] is None
  close(result["params"], TRUTH)
  # The behaviour node was left out: nothing but the test moves drove the wheels.
  assert result["prior"] == SIM_DEFAULTS
  before, after = result["error_before"], result["error_after"]
  assert after["speed_rms_mps"] < before["speed_rms_mps"] / 3
  assert after["yaw_rms_dps"] < before["yaw_rms_dps"] / 3
  saved = yaml.safe_load((tmp_path / "calibration.yaml").read_text(encoding="utf-8"))
  assert saved["nodes"]["sim"]["params"] == result["params"]
  assert (tmp_path / "out" / "identify.md").read_text(encoding="utf-8").startswith("# NervLynx plant identification")
  assert any("now drives like this robot" in line for line in lines)


def test_without_a_yaw_source_track_width_and_drift_are_left_alone(tmp_path: Path) -> None:
  config = project(tmp_path, robot_plant=TRUTH)
  code, result = identify_project(config, IdentifyOptions(sim_time=True, run_dir=tmp_path / "out"), lambda _line: None)
  assert code == 0 and result is not None
  assert "track_width_m" not in result["params"] and "side_balance" not in result["params"]
  assert result["params"]["max_speed_mps"] == pytest.approx(TRUTH["max_speed_mps"], rel=0.05)
  assert any("no yaw-rate source" in note for note in result["notes"])


def test_sim_mode_checks_the_fit_against_the_projects_own_simulator(tmp_path: Path) -> None:
  config = project(tmp_path, robot_plant=None, sim_params=TRUTH)
  code, result = identify_project(config, IdentifyOptions(sim=True, run_dir=tmp_path / "out"), lambda _line: None)
  assert code == 0 and result is not None
  close(result["params"], TRUTH)
  assert not (tmp_path / "calibration.yaml").exists()


def test_a_robot_without_odometry_is_explained(tmp_path: Path) -> None:
  config = project(tmp_path, robot_plant=None)
  lines: list[str] = []
  code, _ = identify_project(config, IdentifyOptions(run_dir=tmp_path / "out"), lines.append)
  assert code == 1 and "wheel_odometry" in lines[-1]


def test_an_estop_stops_the_probe(tmp_path: Path) -> None:
  from robot_core import sysid

  config = project(tmp_path, robot_plant=TRUTH)
  original = sysid.PlantProbe.tick
  calls = {"n": 0}

  def tick(self, ctx):
    calls["n"] += 1
    if calls["n"] == 120:
      ctx.engage_estop("operator")
    return original(self, ctx)

  sysid.PlantProbe.tick = tick
  try:
    code, result = identify_project(config, IdentifyOptions(sim_time=True, run_dir=tmp_path / "out"), lambda _line: None)
  finally:
    sysid.PlantProbe.tick = original
  assert code == 1 and result is not None and "e-stop" in result["aborted"]
  assert not (tmp_path / "calibration.yaml").exists()


def test_plan_stays_within_the_drive_limit_and_each_test_limit() -> None:
  plan = default_plan(0.6)
  assert max(m.duty for m in plan) <= 0.6
  assert all(m.seconds <= 3.0 for m in plan)
  assert {m.kind for m in plan} == {"breakaway", "straight", "spin"}


def test_sim_latency_delays_and_side_balance_drifts() -> None:
  rt = LiveRuntime(clock=SimulatedClock(), seed=1)
  sim = rt.add_node("sim", SkidSteerSim(latency_s=0.2, side_balance=0.05), rate_hz=100)
  rt.start()
  rt.publish_external("drive.state", "DriveState", {"left_applied": 0.8, "right_applied": 0.8})
  rt.run(duration_s=0.15)
  assert sim.body_velocity()[0] == 0.0
  rt.run(duration_s=2.0)
  speed, yaw = sim.body_velocity()
  assert speed > 0.3 and yaw > 0.0  # right side faster: drifts left
  with pytest.raises(ValueError):
    SkidSteerSim(latency_s=-0.1)
  with pytest.raises(ValueError):
    SkidSteerSim(side_balance=0.6)


def test_fit_with_nothing_recorded_explains_itself() -> None:
  result = fit_plant([], have_yaw=True)
  assert result["params"] == {} and result["notes"]
  assert replay_error([], SIM_DEFAULTS, have_yaw=True) == {"speed_rms_mps": None, "yaw_rms_dps": None}
