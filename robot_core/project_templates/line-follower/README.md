# __PROJECT_NAME__ — line follower

Follows a dark line on a light surface using three TCRT5000 (or equivalent) IR reflection
sensors and a proportional controller.  Edit `nodes/follow_line.py` to tune behaviour.

## Quickstart

```bash
nervlynx sim           # watch it follow the line in the browser
nervlynx validate      # check robot.yaml is wired correctly
nervlynx test          # run a 20-second simulation and assert no collisions
nervlynx run           # on the Pi after wiring (see below)
```

## How the controller works

Three sensors (left, centre, right) each return `on_line: true` when over the line.
The weighted error `(right − left) / 2` is in −1…+1; zero means perfectly centred.
A P-gain multiplies the error into an angular (turning) command; linear speed drops
when the error is large so the robot slows before tight curves.

Tune in `nodes/follow_line.py`:

| param | default | effect |
|-------|---------|--------|
| `cruise` | 0.35 | straight-line speed (0–1) |
| `turn_gain` | 0.7 | steering aggressiveness |
| `speed_drop` | 0.5 | how much speed falls off in a turn |

## Hardware

### Bill of materials
- Raspberry Pi (any model with GPIO)
- Two DC motors + L298N motor driver
- 3× TCRT5000 IR reflection sensors (or any digital line sensor)

### Wiring

**Motors (L298N)**

| L298N | Pi BCM |
|-------|--------|
| IN1 (left) | GPIO 5 |
| IN2 (left) | GPIO 6 |
| EN A (left) | GPIO 12 (PWM) |
| IN3 (right) | GPIO 20 |
| IN4 (right) | GPIO 21 |
| EN B (right) | GPIO 13 (PWM) |

**IR sensors** (each has VCC, GND, and a digital OUT pin; LOW = on line with most modules)

| Sensor | Pi BCM |
|--------|--------|
| Left | GPIO 17 |
| Centre | GPIO 27 |
| Right | GPIO 22 |

Set `invert: false` in `robot.yaml` if your module outputs HIGH when on the line.

### Line tips
- Use black electrical tape on a white sheet, or black marker on card.
- Raise sensor height to about 5–10 mm above the surface.
- Use `nervlynx sim` to find good `turn_gain` values before running on hardware.
