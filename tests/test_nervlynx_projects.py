import json
from pathlib import Path

import pytest
from typer.testing import CliRunner

from robot_core.nervlynx_cli import app
from robot_core.scaffold import TEMPLATES, TEMPLATES_DIR
from robot_core.sim import SimWorld, _segment_distance

runner = CliRunner()


def new_project(tmp_path: Path, name: str = "my-rover", *extra: str) -> Path:
  result = runner.invoke(app, ["new", name, "--dir", str(tmp_path), *extra])
  assert result.exit_code == 0, result.stdout
  return tmp_path / name


def test_new_lists_templates_and_needs_a_name() -> None:
  listing = runner.invoke(app, ["new", "--list"])
  assert listing.exit_code == 0
  assert "obstacle-avoider" in listing.stdout and "teleop" in listing.stdout
  bare = runner.invoke(app, ["new"])
  assert bare.exit_code == 2 and "usage: nervlynx new <name>" in bare.stdout


def test_new_creates_a_named_project_and_protects_existing_folders(tmp_path: Path) -> None:
  root = new_project(tmp_path)
  assert (root / "nodes" / "avoid.py").exists()
  assert (root / "robot.yaml").read_text(encoding="utf-8").startswith("name: my-rover\n")
  assert (root / "README.md").read_text(encoding="utf-8").startswith("# my-rover\n")
  again = runner.invoke(app, ["new", "my-rover", "--dir", str(tmp_path)])
  assert again.exit_code == 1 and "already exists and is not empty" in again.stdout
  assert runner.invoke(app, ["new", "my-rover", "--dir", str(tmp_path), "--force"]).exit_code == 0
  bad_name = runner.invoke(app, ["new", "My Rover", "--dir", str(tmp_path)])
  assert bad_name.exit_code == 1 and "must start with a lowercase letter" in bad_name.stdout
  bad_template = runner.invoke(app, ["new", "x", "--template", "hovercraft", "--dir", str(tmp_path)])
  assert bad_template.exit_code == 1 and "choose one of: obstacle-avoider, teleop, follow-me" in bad_template.stdout


def test_obstacle_avoider_template_validates_and_drives_a_minute_without_collisions(tmp_path: Path) -> None:
  root = new_project(tmp_path)
  checked = runner.invoke(app, ["validate", str(root / "robot.yaml")])
  assert checked.exit_code == 0 and "ok in sim and robot modes (4 nodes)" in checked.stdout
  run_dir = tmp_path / "run"
  result = runner.invoke(
    app, ["sim", str(root / "robot.yaml"), "--fast", "--duration-s", "60", "--strict", "--quiet", "--run-dir", str(run_dir)]
  )
  assert result.exit_code == 0, result.stdout
  report = json.loads((run_dir / "report.json").read_text(encoding="utf-8"))
  sim = report["nodes"]["sim"]["status"]
  assert sim["collisions"] == 0 and sim["distance_m"] > 5.0
  assert report["mode"] == "sim" and "front_range" not in report["nodes"]


def test_run_on_a_laptop_uses_mock_pins_and_robot_only_nodes(tmp_path: Path) -> None:
  root = new_project(tmp_path)
  run_dir = tmp_path / "run"
  result = runner.invoke(app, ["run", str(root / "robot.yaml"), "--duration-s", "0.3", "--no-server", "--quiet", "--run-dir", str(run_dir)])
  assert result.exit_code == 0, result.stdout
  report = json.loads((run_dir / "report.json").read_text(encoding="utf-8"))
  assert report["mode"] == "robot" and "sim" not in report["nodes"]
  assert report["nodes"]["front_range"]["status"]["backend"] == "mock"
  assert report["nodes"]["drive"]["status"]["backend"] == "mock"


def test_teleop_template_simulates_cleanly(tmp_path: Path) -> None:
  root = new_project(tmp_path, "driver", "--template", "teleop")
  assert runner.invoke(app, ["validate", str(root / "robot.yaml")]).exit_code == 0
  result = runner.invoke(app, ["sim", str(root / "robot.yaml"), "--fast", "--duration-s", "5", "--strict", "--quiet", "--run-dir", str(tmp_path / "run")])
  assert result.exit_code == 0, result.stdout


def test_follow_me_template_keeps_a_walking_person_in_view(tmp_path: Path) -> None:
  root = new_project(tmp_path, "buddy", "--template", "follow-me")
  checked = runner.invoke(app, ["validate", str(root / "robot.yaml")])
  assert checked.exit_code == 0 and "ok in sim and robot modes (5 nodes)" in checked.stdout
  run_dir = tmp_path / "run"
  result = runner.invoke(app, ["sim", str(root / "robot.yaml"), "--fast", "--duration-s", "120", "--strict", "--quiet", "--run-dir", str(run_dir)])
  assert result.exit_code == 0, result.stdout
  frames = [json.loads(line) for line in (run_dir / "trace.jsonl").read_text(encoding="utf-8").splitlines()]
  views = [bool(m["payload"]["detections"]) for m in frames if m["topic"] == "detections.front"]
  assert len(views) > 1000 and sum(views) / len(views) > 0.9
  report = json.loads((run_dir / "report.json").read_text(encoding="utf-8"))
  assert report["nodes"]["sim"]["status"]["collisions"] == 0 and "detector" not in report["nodes"]


def test_commands_explain_a_missing_robot_yaml(tmp_path: Path, monkeypatch) -> None:
  monkeypatch.chdir(tmp_path)
  for command in ("sim", "run", "validate"):
    result = runner.invoke(app, [command])
    assert result.exit_code == 1
    assert "robot.yaml not found. Create a project with: nervlynx new my-robot" in result.stdout


def test_every_template_folder_is_offered() -> None:
  assert {path.name for path in TEMPLATES_DIR.iterdir() if path.is_dir()} == set(TEMPLATES)


@pytest.mark.parametrize("template", sorted(TEMPLATES))
def test_every_template_validates_simulates_tests_and_runs(template: str, tmp_path: Path, monkeypatch) -> None:
  root = new_project(tmp_path, "starter", "--template", template)
  monkeypatch.chdir(root)
  commands = [["validate"], ["sim", "--fast", "--duration-s", "60", "--strict", "--quiet"], ["test"]]
  if template != "follow-me":  # its detector needs the `ai` extra and a model download
    commands.append(["run", "--duration-s", "0.3", "--no-server", "--quiet"])
  for command in commands:
    result = runner.invoke(app, command)
    assert result.exit_code == 0, f"nervlynx {' '.join(command)}: {result.stdout}"


def simulate(root: Path, run_dir: Path, seconds: int) -> tuple[dict, list[dict]]:
  result = runner.invoke(app, ["sim", str(root / "robot.yaml"), "--fast", "--duration-s", str(seconds), "--strict", "--quiet", "--run-dir", str(run_dir)])
  assert result.exit_code == 0, result.stdout
  status = json.loads((run_dir / "report.json").read_text(encoding="utf-8"))["nodes"]["sim"]["status"]
  odom = [json.loads(line)["payload"] for line in (run_dir / "trace.jsonl").read_text(encoding="utf-8").splitlines() if '"odom"' in line]
  return status, [p for p in odom if "x_m" in p]


def test_line_follower_template_laps_the_line_without_leaving_it(tmp_path: Path) -> None:
  status, odom = simulate(new_project(tmp_path, "tracer", "--template", "line-follower"), tmp_path / "run", 120)
  world = SimWorld.from_dict(status["world"])
  legs = list(zip(world.line, world.line[1:]))
  assert len(odom) > 1000
  assert max(min(_segment_distance(p["x_m"], p["y_m"], a, b) for a, b in legs) for p in odom) < 0.05
  lap_m = sum(((b[0] - a[0]) ** 2 + (b[1] - a[1]) ** 2) ** 0.5 for a, b in legs)
  assert status["distance_m"] > 1.5 * lap_m


def test_wall_follower_template_laps_the_room_near_its_wall(tmp_path: Path) -> None:
  status, odom = simulate(new_project(tmp_path, "corridor", "--template", "wall-follower"), tmp_path / "run", 120)
  # Round both obstacles, along the far wall, and back.
  assert max(p["x_m"] for p in odom) > 4.0 and max(p["y_m"] for p in odom) > 1.5
  assert odom[-1]["distance_m"] > 12.0 and status["collisions"] == 0


BLIND = """
name: blind
nodes:
  - {plugin: scripted_drive, rate_hz: 20, params: {steps: [{linear: 0.6, angular: 0.0, duration_s: 60}]}}
  - plugin: skid_steer_drive
    rate_hz: 50
    params: {driver: l298n, left: [{name: left, in1: 5, in2: 6, en: 12}], right: [{name: right, in1: 20, in2: 21, en: 13}]}
  - {plugin: skid_steer_sim, rate_hz: 50, params: {world: {width_m: 3.0, height_m: 2.0}}}
test:
  duration_s: 10
"""


@pytest.mark.parametrize(
  ("limits", "exit_code", "message"),
  [
    ("  max_collisions: 0\n", 1, "collisions 1 > max_collisions 0"),
    ("  max_collisions: 1\n  min_distance_m: 1.0\n  max_node_errors: 0\n", 0, "PASS"),
    ("  min_distance_m: 5.0\n", 1, "m < min_distance_m 5.0"),
    ("  max_colisions: 0\n", 2, "unknown test key: max_colisions"),
    ("  max_collisions: none\n", 2, "test.max_collisions must be an integer >= 0"),
  ],
)
def test_nervlynx_test_enforces_the_limits_in_robot_yaml(limits: str, exit_code: int, message: str, tmp_path: Path, monkeypatch) -> None:
  monkeypatch.chdir(tmp_path)
  Path("robot.yaml").write_text(BLIND + limits, encoding="utf-8")
  result = runner.invoke(app, ["test"])
  assert result.exit_code == exit_code and message in result.stdout, result.stdout


def test_nervlynx_test_counts_node_errors(tmp_path: Path, monkeypatch) -> None:
  root = new_project(tmp_path)
  monkeypatch.chdir(root)
  (root / "nodes" / "avoid.py").write_text(
    'from nervlynx import node\n\n\n@node(inputs=["range.front"], outputs="cmd.drive", rate_hz=20)\ndef avoid(front, *, stop_m=0.4, clear_m=0.7):\n  raise RuntimeError("oops")\n',
    encoding="utf-8",
  )
  with (root / "robot.yaml").open("a", encoding="utf-8") as f:
    f.write("test:\n  max_node_errors: 0\n")
  result = runner.invoke(app, ["test"])
  assert result.exit_code == 1 and "max_node_errors 0" in result.stdout, result.stdout
