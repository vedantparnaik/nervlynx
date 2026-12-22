from pathlib import Path

import yaml

from robot_core.bringup import FAIL, PASS, SKIP, WARN, BringupOptions, _Seen, bringup_project, check_listen

DRIVE = {
  "name": "drive",
  "plugin": "skid_steer_drive",
  "rate_hz": 50,
  "params": {"driver": "l298n", "max_speed": 0.6, "left": [{"name": "left", "in1": 5, "in2": 6, "en": 12}], "right": [{"name": "right", "in1": 20, "in2": 21, "en": 13}]},
}


def project(tmp_path: Path, *extra: dict) -> Path:
  nodes = [
    {"plugin": "scripted_drive", "params": {"steps": [{"linear": 0.5, "angular": 0.0, "duration_s": 5.0}]}},
    DRIVE,
    {"name": "front_range", "plugin": "hcsr04_range", "only": "robot", "params": {"trigger": 23, "echo": 24, "max_range_m": 2.0, "mock_distance_m": 0.6}},
    {"name": "imu", "plugin": "mpu6050_imu", "params": {"calibrate_samples": 5}},
    {"name": "beat", "plugin": "heartbeat", "params": {"pin": 17}},
    {"name": "enc_left", "plugin": "wheel_encoder", "params": {"pin_a": 4, "name": "left"}},
    {"name": "sim", "plugin": "skid_steer_sim", "only": "sim", "rate_hz": 50},
    *extra,
  ]
  config = tmp_path / "robot.yaml"
  config.write_text(yaml.safe_dump({"name": "bench", "hardware": {"backend": "mock"}, "nodes": nodes}, sort_keys=False), encoding="utf-8")
  return config


def by(results, node: str, stage: str):
  return next(r for r in results if r.node == node and r.stage == stage)


def test_bringup_checks_every_part_and_writes_a_report(tmp_path: Path) -> None:
  config = project(tmp_path)
  lines: list[str] = []
  code, results = bringup_project(config, BringupOptions(listen_s=0.6, motors=True, motor_s=0.3, run_dir=tmp_path / "out"), lines.append)
  assert code == 0, "\n".join(lines)
  # Behaviour and simulator nodes are never started.
  assert {r.node for r in results} == {"drive", "front_range", "imu", "beat", "enc_left"}
  assert all(r.status == WARN for r in results if r.stage == "set up")  # mock pins
  assert by(results, "front_range", "listen").status == PASS
  assert by(results, "imu", "listen").status == PASS
  assert by(results, "beat", "listen").status == PASS
  assert by(results, "beat", "e-stop").status == PASS
  assert by(results, "drive", "e-stop").status == PASS
  # The mock encoder counts on its own, so each motor shows as turning forward.
  assert by(results, "drive", "motor left").status == PASS
  report = (tmp_path / "out" / "bringup.md").read_text(encoding="utf-8")
  assert report.startswith("# NervLynx bring-up") and "front_range (hcsr04_range)" in report
  assert lines[-1].startswith("bringup_done")


def test_a_part_that_fails_to_set_up_is_reported_and_the_rest_still_run(tmp_path: Path, monkeypatch) -> None:
  from robot_core import sensors

  def broken(self, ctx):
    raise OSError("[Errno 121] Remote I/O error")

  monkeypatch.setattr(sensors.MPU6050Imu, "setup", broken)
  config = project(tmp_path)
  code, results = bringup_project(config, BringupOptions(listen_s=0.4, run_dir=tmp_path / "out"), lambda _line: None)
  assert code == 1
  imu = by(results, "imu", "set up")
  assert imu.status == FAIL and "Remote I/O error" in imu.summary
  assert by(results, "front_range", "listen").status == PASS
  assert by(results, "drive", "motors").status == SKIP


def test_without_encoders_the_operator_confirms_each_motor(tmp_path: Path) -> None:
  config = tmp_path / "robot.yaml"
  config.write_text(yaml.safe_dump({"name": "bench", "hardware": {"backend": "mock"}, "nodes": [DRIVE]}), encoding="utf-8")
  asked: list[str] = []
  answers = iter([True, False])

  def ask(question: str):
    asked.append(question)
    return next(answers)

  code, results = bringup_project(config, BringupOptions(listen_s=0.2, motors=True, motor_s=0.2, run_dir=tmp_path / "out"), lambda _line: None, ask)
  assert code == 1
  assert [r.status for r in results if r.stage.startswith("motor ")] == [PASS, FAIL]
  assert "motor left" in asked[0] and "motor right" in asked[1]


def test_listen_checks_catch_readings_that_make_no_sense() -> None:
  still = _Seen(count=10, payloads=[{"accel_mps2": [0.0, 0.0, 0.05], "gyro_dps": [0.0, 0.0, 0.0]}] * 10)
  assert check_listen("imu", "mpu6050_imu", still, {}, 1.0).status == FAIL
  spinning = _Seen(count=10, payloads=[{"accel_mps2": [0.0, 0.0, 9.8], "gyro_dps": [0.0, 0.0, 12.0]}] * 10)
  assert check_listen("imu", "mpu6050_imu", spinning, {}, 1.0).status == WARN
  maxed = _Seen(count=10, payloads=[{"distance_m": 2.0, "max_range_m": 2.0}] * 10)
  assert check_listen("r", "hcsr04_range", maxed, {}, 1.0).status == WARN
  silent = _Seen()
  assert check_listen("r", "vl53l0x_range", silent, {}, 1.0).status == FAIL
  assert check_listen("cam", "camera", silent, {"frames": 0}, 1.0).status == FAIL
  assert check_listen("gps", "gps_nmea", silent, {"sentences": 40, "fix": False, "sats": 3}, 1.0).status == WARN
  assert check_listen("link", "esp32_link", silent, {"connected": False, "port": "/dev/ttyUSB0"}, 1.0).status == FAIL
  assert check_listen("beat", "heartbeat", silent, {"toggling": False, "pin": 17}, 1.0).status == FAIL


def test_a_config_without_hardware_is_explained(tmp_path: Path) -> None:
  config = tmp_path / "robot.yaml"
  config.write_text(yaml.safe_dump({"name": "x", "nodes": [{"plugin": "scripted_drive", "params": {"steps": [{"linear": 0.1, "duration_s": 1.0}]}}]}), encoding="utf-8")
  lines: list[str] = []
  code, _ = bringup_project(config, BringupOptions(run_dir=tmp_path / "out"), lines.append)
  assert code == 1 and "no hardware nodes" in lines[-1]


def test_line_sensors_that_all_see_a_line_suggest_invert() -> None:
  seen = _Seen(count=30, payloads=[{"on_line": True}])
  stuck = check_listen("ir", "ir_line_sensors", seen, {"on_line": {"left": True, "right": True}}, 1.0)
  assert stuck.status == WARN and "flip invert" in stuck.fix
  fine = check_listen("ir", "ir_line_sensors", seen, {"on_line": {"left": False, "right": True}}, 1.0)
  assert fine.status == PASS and fine.summary == "left off the line, right on the line"
