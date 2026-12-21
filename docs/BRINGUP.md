# Bring-up and plant identification

Two commands for the first hour with a new robot, both run on the robot itself.

## `nervlynx bringup`: is everything wired?

```bash
nervlynx bringup                 # sensors, e-stop, heartbeat; motors stay off
nervlynx bringup --motors        # also turns each motor for a second (wheels off the ground)
```

It starts only the hardware nodes in `robot.yaml` (the drive, sensors, cameras, the ESP32
link, servos, GPS, LiDAR, odometry, the heartbeat), never your `nodes/*.py`, the simulator,
or agents, so nothing but the bring-up moves the robot. Then:

| stage | what passes |
| --- | --- |
| set up | the node opens its pins, bus, or port. A part that fails is reported with the error and left out, and the rest are still checked. A part on mock pins is a warning: it was not really tested. |
| listen | with the motors idle, every sensor publishes. Range sensors stay inside their range and are not stuck at max range, an IMU feels about 1 g and almost no spin, LiDAR scans have points, the camera delivers frames, the GPS sends sentences (a fix is a warning until it has one), the ESP32 link answers, and the heartbeat pin toggles. |
| e-stop | with the e-stop engaged, every motor is held at zero and the heartbeat stops toggling, so a motor cut-off circuit would cut power. |
| motors | (`--motors`) each motor turns forward on its own. Wheel encoders (or the ESP32 link's counts) on that side confirm it turned and which way; without encoders, it asks you. |

The report is printed and saved as `logs/bringup/<time>/bringup.md` and `bringup.json`. The
exit code is 1 when anything failed, so it works in a script.

## `nervlynx identify`: make the simulator drive like this robot

A simulator with no delay, no stiction, and perfectly matched motors makes every
controller look good. `identify` measures the real robot and fits `skid_steer_sim` to it:

```bash
nervlynx identify                # on the robot, 1.5 m clear in front and behind
nervlynx identify --duty-scale 0.6   # gentler, in a small room
nervlynx identify --sim          # check the fit against the project's own simulator
```

It drives a breakaway ramp (creeping duties from rest), three straight speeds forward and
back, and spins both ways, about a minute in all. Every move is a drive calibration test:
raw duty for at most 3 s, never above the drive's `max_speed`, stopped at once by the
e-stop or any drive command (and then identify stops too). From duty, wheel odometry, and
an IMU's gyro it fits:

| parameter | measured from |
| --- | --- |
| `stiction_duty` | the lowest duty that moved the robot from rest |
| `max_speed_mps` | steady speed against duty on the straight moves |
| `time_constant_s`, `latency_s` | the 10% and 63% rise times of each straight move |
| `track_width_m` | spin rate against the wheel speed the fit predicts; wider than the ruler says, because skid-steer wheels slip |
| `side_balance` | how much the robot turns while driving straight |

Speed needs `wheel_odometry` (encoders). Yaw rate comes from an IMU (`mpu6050_imu` or
`bno055_imu`; `--imu-axis` picks the yaw axis), because wheel odometry cannot see wheels
slipping. Without an IMU, the track width and side balance are left as they were. If your
`odom` comes from something that sees slip (a tracker, SLAM), pass `--yaw-from-odom`.

To check the fit, identify replays the recorded duties through the simulator as it was and
as fitted, and reports how far each is from what the robot really did (RMS speed and yaw
rate). The fitted parameters are saved for the project's `only: sim` `skid_steer_sim` node
in `calibration.yaml`, so `nervlynx sim` and `nervlynx test` drive like this robot from then
on. `logs/identify/<time>/identify.json` keeps every sample.

`skid_steer_sim` has two parameters for this: `latency_s` (dead time before a duty change
takes effect) and `side_balance` (the right side runs that fraction faster, the left that
much slower). Both are off by default.
