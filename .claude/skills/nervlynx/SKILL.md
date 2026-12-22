---
name: nervlynx
description: Build, simulate, test, and run NervLynx robot projects (robot.yaml + nodes/*.py) in the simulator and on a Raspberry Pi. Use when the user wants to start a robot project, write or change a @node, run nervlynx sim/test, bring up or identify a real robot, or deploy to a Pi.
---

# NervLynx

NervLynx is a lightweight robot runtime for Raspberry Pi-class boards. A project is a
folder with a `robot.yaml` (the graph: nodes, hardware, safety) and `nodes/*.py` (the
robot's behaviour as plain Python functions). The same project runs in a 2D simulator on
a laptop and on the real robot.

## The loop

Work in this order, and do not move to the real robot until the simulator passes.

1. **Create**: `nervlynx new <name>` (default template `obstacle-avoider`).
   `nervlynx new --list` shows the templates: `obstacle-avoider`, `teleop`, `follow-me`,
   `line-follower`, `wall-follower`, `turtlebot3`. Pick the closest one rather than starting empty.
2. **Edit** `nodes/*.py` and `robot.yaml` (see below).
3. **Validate**: `nervlynx validate` checks the config and nodes for both sim and robot
   modes. Fix everything it reports before going on.
4. **Test**: `nervlynx test` runs the simulator in fast, repeatable mode and checks the
   `test:` section of `robot.yaml`. Exit 0 is PASS, 1 is FAIL, 2 is a config error.
   `nervlynx sim --fast --duration-s 60 --strict` is the stricter variant: it exits 2 on
   node errors, watchdog faults, e-stops, or collisions.
5. **Watch**: `nervlynx sim` serves a dashboard at http://127.0.0.1:9120/ until Ctrl-C.
   It blocks, so run it in the background, or give it `--duration-s`, and tell the user
   to open the URL. Never leave it running unattended when you are done.
6. **Robot** (only with the user's go-ahead, see Safety): `doctor`, `scan`, `bringup`,
   `identify`, then `deploy` or `run`.

Every run writes a report and trace under `logs/`. Read the report when a test fails;
it names the node, the fault, and the time.

## Writing a node

```python
from nervlynx import node


@node(inputs=["range.front"], outputs="cmd.drive", rate_hz=20, max_age_s=0.5)
def avoid(front, *, state, stop_m=0.4, cruise=0.45, turn=0.6):
  if front["distance_m"] < stop_m:
    return {"linear": 0.0, "angular": turn}
  return {"linear": cruise, "angular": 0.0}
```

- Positional parameters get the newest payload of each input topic, in order.
- Keyword-only parameters are settings; `params:` in `robot.yaml` overrides them.
- `state` (a dict kept between calls) and `ctx` (the node context) are filled in for you.
- With `rate_hz` it runs at that rate; without it, on every incoming message.
- The node waits until every input has arrived and pauses while any input is older than
  `max_age_s`, so a dead sensor lets the drive deadman stop the robot. Keep that; do not
  set `max_age_s=None` on a node that drives.
- Return `None` (publish nothing), a dict (the single output), a scalar (published as
  `{"value": x}`), a dict keyed by topic (several outputs), or a list of (topic, payload).
- Drive commands go on `cmd.drive` as `{"linear": m/s, "angular": rad/s}`.

Add the node to `robot.yaml` by its function name:

```yaml
nodes:
  - plugin: avoid
    params: {stop_m: 0.4}
```

## robot.yaml essentials

- `hardware.backend: auto` uses real pins on a Pi and mock pins everywhere else.
- `only: sim` / `only: robot` on a node limits where it runs. The simulated room,
  robot, and sensors (`skid_steer_sim`) are `only: sim`; real sensors are `only: robot`.
- Built-in nodes include `skid_steer_drive` (L298N, TB6612, BTS7960), `skid_steer_sim`,
  `hcsr04_range`, `vl53l0x_range`, `ir_line_sensors`, `mpu6050_imu`, `bno055_imu`, `wheel_encoder`,
  `wheel_odometry`, `camera`, `detector`, `lidar`, `gps_nmea`, `pca9685_servos`,
  `esp32_link`, `opencr` (TurtleBot3), `heartbeat`, `skills`, `agent`, `voice`, and `ros2_bridge`.
- Pins are BCM numbers. Keep `max_speed` low and `deadman_s` short on a new robot.
- A `test:` section makes `nervlynx test` meaningful:

```yaml
test:
  duration_s: 30
  max_collisions: 0
  min_distance_m: 2.0
  max_node_errors: 0
```

Copy the structure of the template's `robot.yaml` rather than inventing keys; the
project's own README shows the wiring for its template.

## On the robot

These run on the Pi itself (over SSH, or by the user):

- `nervlynx doctor`: checks the machine for setup problems and prints a plain-English fix.
- `nervlynx scan`: finds I2C, USB serial, and camera devices and suggests nodes.
- `nervlynx bringup`: checks every wired part (sets up, readings make sense, the e-stop
  holds the motors and stops the heartbeat) and writes `logs/bringup/<time>/bringup.md`.
  Exit 1 when anything failed. `--motors` also turns each motor briefly to check its
  direction.
- `nervlynx identify`: drives about a minute of short test moves and fits the simulator
  (stiction, top speed, response time, delay, track width, drift), saving the result in
  `calibration.yaml` so `nervlynx sim` and `nervlynx test` drive like this robot.
  Needs wheel odometry; an IMU adds track width and drift. `--duty-scale 0.6` is gentler
  in a small room; `--no-save` reports only. `nervlynx identify --sim` runs the same moves
  in the simulator and is safe anywhere.
- `nervlynx deploy pi@<host> --service` (from the laptop) copies the project, validates
  it on the robot, and runs it as a systemd service. Add
  `--remote-nervlynx '~/.venv/bin/nervlynx'` when NervLynx lives in a virtualenv there.
  `nervlynx logs <host>` follows it; `nervlynx pull <host>` brings runs back.
- `nervlynx run` runs on the robot by hand; `--control` allows driving from the
  dashboard (pair it with `--control-token`).

Install on a Pi with
`curl -fsSL https://raw.githubusercontent.com/vedantparnaik/nervlynx/main/deploy/pi/install.sh | bash`,
and anywhere else with `pip install "git+https://github.com/vedantparnaik/nervlynx"`.

## Safety

A real robot can hurt people and itself. Before any command that can move real motors
(`bringup --motors`, `identify` without `--sim`, `run`, `deploy --service`, `deploy
--restart`), stop and confirm with the user that:

- the wheels are off the ground (`bringup --motors`) or there is about 1.5 m clear in
  front and behind (`identify`),
- someone can reach the e-stop or the power.

Never pass `-y`/`--yes` to skip those prompts unless the user asked for it. Never remove
or loosen the safety layers to make something work: the deadman, the latched e-stop,
`max_age_s`, `critical: true` on the drive, the stall guard, or the heartbeat. If a node
pauses because its input is stale, fix the sensor or its rate, not the timeout.

## When something fails

1. Run `nervlynx validate` and fix what it says.
2. Run `nervlynx doctor` (on the machine that failed) and follow its fix.
3. Read the run report under `logs/` for the node and fault.
4. In the simulator, reproduce with `nervlynx sim --fast --strict --duration-s 30`.

More detail is in the repository's docs: `docs/GETTING_STARTED.md`,
`docs/LIVE_RUNTIME.md`, `docs/BRINGUP.md`, `docs/AGENTS.md`, `docs/MESH.md`, and
`docs/ROS2.md`.
