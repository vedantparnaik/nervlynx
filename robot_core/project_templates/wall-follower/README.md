# __PROJECT_NAME__ — wall follower

Keeps the robot at a fixed distance from the right wall using a PD controller driven by a
side-facing ultrasonic (HC-SR04) or time-of-flight (VL53L0X) sensor.  A front sensor
triggers in-place left turns to avoid obstacles.  Edit `nodes/follow_wall.py` to tune.

## Quickstart

```bash
nervlynx sim           # watch it in the simulated corridor
nervlynx validate      # check robot.yaml
nervlynx test          # a simulated minute: keeps moving, hits nothing
nervlynx run           # on the Pi after wiring
```

## How the controller works

```
error = side_distance − target_m        (positive = too far from wall)
angular = −(Kp × error + Kd × Δerror)  (negative = turn right, positive = turn left)
```

The derivative term `Kd × Δerror` damps oscillation; without it the robot snakes.

Tune in `nodes/follow_wall.py`:

| param | default | effect |
|-------|---------|--------|
| `target_m` | 0.25 | desired gap to wall (metres) |
| `cruise` | 0.35 | forward speed |
| `kp` | 1.2 | proportional gain (higher = snappier but may oscillate) |
| `kd` | 0.4 | derivative gain (higher = more damping) |
| `front_stop_m` | 0.35 | obstacle clearance distance |

## Hardware

### Bill of materials
- Raspberry Pi (any model with GPIO)
- Two DC motors + L298N motor driver
- 2× HC-SR04 ultrasonic sensors (or swap to VL53L0X in `robot.yaml`)

### Wiring

**Motors (L298N)** — same as obstacle-avoider template

| L298N | Pi BCM |
|-------|--------|
| IN1 (left) | GPIO 5 |
| IN2 (left) | GPIO 6 |
| EN A (left) | GPIO 12 (PWM) |
| IN3 (right) | GPIO 20 |
| IN4 (right) | GPIO 21 |
| EN B (right) | GPIO 13 (PWM) |

**Sensors**

| Sensor | Trigger | Echo |
|--------|---------|------|
| Front HC-SR04 | GPIO 23 | GPIO 24 |
| Side HC-SR04 (pointing right) | GPIO 16 | GPIO 19 |

> The echo pin on HC-SR04 outputs 5 V. Use a 1 kΩ / 2 kΩ voltage divider before the Pi's
> 3.3 V GPIO, or swap to a VL53L0X which is 3.3 V native.

### Switching to VL53L0X

Change the side sensor in `robot.yaml`:

```yaml
- name: side_range
  plugin: vl53l0x_range
  only: robot
  params: {bus: 1, address: 0x29, name: side, max_range_m: 0.8}
```
