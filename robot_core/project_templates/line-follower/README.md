# __PROJECT_NAME__ — line follower

Follows a dark line on a light surface using three TCRT5000 (or equivalent) IR reflection
sensors and a proportional controller.  Edit `nodes/follow_line.py` to tune behaviour.

## Quickstart

```bash
nervlynx sim           # watch it follow the line in the browser
nervlynx validate      # check robot.yaml is wired correctly
nervlynx test          # a simulated minute: follows the line, hits nothing
nervlynx run           # on the Pi after wiring (see below)
```

## How the controller works

Three sensors (left, centre, right) each return `on_line: true` when over the line.
They combine into an error from +1 (the line is to the left) to −1 (to the right); zero
means centred. A P-gain multiplies the error into an angular (turning) command, positive
to the left; linear speed drops when the error is large so the robot slows in curves. When
all three lose the line, the robot turns in place towards the side it last saw it.

Tune in `nodes/follow_line.py`:

| param | default | effect |
|-------|---------|--------|
| `cruise` | 0.35 | straight-line speed (0–1) |
| `turn_gain` | 0.7 | steering aggressiveness |
| `speed_drop` | 0.5 | how much speed falls off in a turn |
| `search_turn` | 0.4 | turning speed while looking for a lost line |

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

**IR sensors** (each has VCC, GND, and a digital OUT pin). Power them from the Pi's **3.3 V** pin,
not 5 V: their output follows their supply, and the Pi's GPIO is not 5 V tolerant.

| Sensor | Pi BCM |
|--------|--------|
| Left | GPIO 17 |
| Centre | GPIO 27 |
| Right | GPIO 22 |

Most modules output HIGH over a dark line, which is what `robot.yaml` expects. Add
`invert: true` to a sensor whose output is LOW over the line. `nervlynx bringup` shows what
each one sees: over bare floor they should all be off the line.

### Line tips
- Use black electrical tape on a white sheet, or black marker on card.
- Mount the sensors in a row at the front, close enough that at least one always sees the
  line: about 25 mm apart for a 30 mm line, closer for narrower tape.
- Raise sensor height to about 5–10 mm above the surface.
- Use `nervlynx sim` to find good `turn_gain` values before running on hardware.
