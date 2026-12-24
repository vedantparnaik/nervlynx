# Break the robot: what happens to the motors when something fails

The same small rover on NervLynx and on ROS 2 Jazzy. Each run lets it drive, breaks one
thing, and times how long its motors keep power. **The motors are simulated, and these are
not Raspberry Pi numbers**: everything ran on an x86 cloud VM.

## In short

- **"NervLynx stops by itself and ROS 2 does not" is false.** ROS 2's standard drive
  controller, `diff_drive_controller`, stops after 0.5 s without commands by default. It
  stopped for every controller failure we tried.
- **NervLynx did worse in one case that matters.** By default it runs everything in one
  process. When that process was killed or frozen, or when the controller got stuck in C code that
  holds Python's lock, the motors never stopped. `diff_drive_controller` runs in a process
  of its own, so it stopped in 0.5 s. Putting NervLynx's motors in their own process (its
  mesh) fixes this: 0.25 s.
- **NervLynx did better in two.** A silent LiDAR stops the rover by default (1.2 s), and the
  ROS 2 rover drove on, blind, until we added a check. And a motor driver you write
  yourself on ROS 2 has no protection until you add one: it drove on after every failure
  except a normal stop (and, in Python with everything in one process, an exception).
- **Nothing in software survives the motor driver's own process dying**, on either. That
  takes hardware. NervLynx ships a heartbeat pin for such a circuit; the circuit here is simulated.
- **With protections added, ROS 2 matched or beat NervLynx's defaults** in every case we
  could compare, except one that needs separate processes (see below).

## Results

Time from the fault until the motors lost power for good. Median of 5 runs. **Never** means
still driving 10 s later.

| What broke | NervLynx, defaults | NervLynx + simulated circuit | ROS 2 `diff_drive_controller`, defaults | ROS 2 `diff_drive_controller`, protections on | ROS 2, own motor driver, no protections |
| --- | ---: | ---: | ---: | ---: | ---: |
| Controller throws an exception | 0.25 s | 0.25 s | 0.49 s | 0.25 s | **never** |
| Controller stuck in a loop | 0.52 s | 0.08 s | 0.50 s | 0.25 s | **never** |
| Controller stuck in C code that holds Python's lock | **never** | 0.08 s | not run (C++ controller) | not run (C++ controller) | **never** (Python) |
| Controller's process killed | **never** | 0.07 s | 0.50 s | 0.25 s | **never** |
| Controller's process frozen | **never** | 0.09 s | 0.50 s | 0.25 s | **never** |
| Motor driver's process killed | **never** | 0.07 s | **never** | **never** | **never** |
| Motor driver's process frozen | **never** | 0.09 s | **never** | **never** | **never** |
| IMU goes silent | 1.20 s | 1.20 s | 0.50 s | 0.25 s | **never** |
| LiDAR goes silent | 1.16 s | 1.16 s | **never** | 1.15 s | **never** |
| Ctrl-C (a normal stop) | 0.01 s | 0.01 s | 0.00 s | 0.00 s | 0.00 s |

NervLynx here is one process, so killing the controller's process kills the motor driver
too. The ROS 2 columns use one process per node, and the last one was the same in C++ and Python.

<details>
<summary>Every variant, including NervLynx over its mesh and ROS 2 in one process</summary>

| | Controller throws an exception | Controller stuck in a loop | Controller stuck in C code that holds Python's lock | Controller's process killed | Controller's process frozen | Motor driver's process killed | Motor driver's process frozen | IMU goes silent | LiDAR goes silent | Ctrl-C (a normal stop) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| NervLynx | 0.25 s | 0.52 s | **never** | **never** | **never** | **never** | **never** | 1.20 s | 1.16 s | 0.01 s |
| NervLynx + simulated heartbeat circuit | 0.25 s | 0.08 s | 0.08 s | 0.07 s | 0.09 s | 0.07 s | 0.09 s | 1.20 s | 1.16 s | 0.01 s |
| NervLynx over its UDP mesh | 0.25 s | 0.25 s | 0.25 s | 0.25 s | 0.26 s | **never** | **never** | 1.22 s | 1.16 s | 0.00 s |
| NervLynx over its UDP mesh + simulated heartbeat circuit | 0.25 s | 0.25 s | 0.25 s | 0.25 s | 0.26 s | 0.08 s | 0.08 s | 1.22 s | 1.16 s | 0.00 s |
| NervLynx, controller as a `LiveNode` class |  |  |  |  |  |  |  |  | **never** |  |
| ROS 2, `diff_drive_controller` with its defaults | 0.49 s | 0.50 s |  | 0.50 s | 0.50 s | **never** | **never** | 0.50 s | **never** | 0.00 s |
| ROS 2, `diff_drive_controller`, protections on | 0.25 s | 0.25 s |  | 0.25 s | 0.25 s | **never** | **never** | 0.25 s | 1.15 s | 0.00 s |
| ROS 2 C++, own motor driver | **never** | **never** |  | **never** | **never** | **never** | **never** | **never** | **never** | 0.00 s |
| ROS 2 C++, own motor driver, timeouts added | 0.24 s | 0.26 s |  | 0.26 s | 0.26 s | **never** | **never** | 0.25 s | 1.16 s | 0.00 s |
| ROS 2 C++, own motor driver, QoS events added | 0.24 s | 0.24 s |  | 0.24 s | 0.25 s | **never** | **never** | 0.24 s | 1.14 s | 0.00 s |
| ROS 2 Python, own motor driver | **never** | **never** | **never** | **never** | **never** | **never** | **never** | **never** | **never** | 0.00 s |
| ROS 2 Python, own motor driver, timeouts added | 0.25 s | 0.23 s | 0.23 s | 0.26 s | 0.25 s | **never** | **never** | 0.27 s | 1.16 s | 0.00 s |
| ROS 2 Python, own motor driver, QoS events added | 0.04 s | 0.24 s | 0.25 s | 0.24 s | 0.24 s | **never** | **never** | 0.25 s | 1.15 s | 0.00 s, **never in 1 of 5** |
| ROS 2 C++, one process | **never** | **never** |  | **never** | **never** | **never** | **never** | **never** | **never** | 0.01 s |
| ROS 2 C++, one process, timeouts and threads added | **never** | 0.25 s |  | **never** | **never** | **never** | **never** | 0.25 s | 1.15 s | 0.01 s |
| ROS 2 Python, one process | 0.00 s | **never** | **never** | **never** | **never** | **never** | **never** | **never** | **never** | 0.00 s |
| ROS 2 Python, one process, timeouts and threads added | 0.00 s | 0.26 s | **never** | **never** | **never** | **never** | **never** | 0.27 s | 1.22 s | 0.00 s |

</details>

Every run is in [`results/x86_64.json`](results/x86_64.json); `break_robot.py --show` prints the table from it.

## Why

- **NervLynx's deadman** stops the motors 0.25 s after the last command, and its stall guard
  covers a stuck controller after 0.5 s. Both are threads or nodes of the same Python
  process. Frozen, killed, or with Python's lock held elsewhere, neither can run.
- **`diff_drive_controller`** has a `cmd_vel_timeout`, [0.5 s by default](https://control.ros.org/jazzy/doc/ros2_controllers/diff_drive_controller/doc/userdoc.html),
  and runs in `ros2_control_node`, away from your own nodes.
- **Lost sensors.** A NervLynx `@node` function pauses when any input is older than
  `max_age_s` (1 s by default), and then the deadman stops the motors. That check makes it
  slower than ROS 2 when the IMU dies: the ROS 2 controller publishes only when an IMU
  message arrives, so its commands stop at once. A NervLynx controller written as a
  `LiveNode` class has no such check, and drove on without its LiDAR like the ROS 2 one.
- **A C++ exception in a one-process ROS 2 rover** ends the process without cleaning up, so
  the pins stay on even with timeouts. NervLynx catches the exception instead. This is
  the one case where protected ROS 2 lost to NervLynx's defaults, and one process per node avoids it.

## What was set up

- **NervLynx** (commit `e30c74f`): `nervlynx run` with the real `skid_steer_drive` node and
  default safety settings. `critical: true` is on for the drive, as in every template.
- **ROS 2 Jazzy** (`rclpy` 7.1.13, `rclcpp` 28.1.23, `controller_manager` 4.50.0,
  `diff_drive_controller` 4.43.1, from RoboStack), Fast DDS.
- **"Own motor driver"** is a node that sets the PWM pins on each command and turns them off
  on a normal exit, as many hobby rovers do.
- **Protections on** use NervLynx's limits, to compare mechanisms rather than settings: 0.25 s
  for commands and 1 s for the obstacle distance. "Timeouts" are hand-written age checks;
  "QoS events" are deadline and liveliness callbacks. One-process rovers also get a
  `MultiThreadedExecutor`, so a stuck callback cannot block the motor timer. For
  `diff_drive_controller`, `cmd_vel_timeout` is 0.25 s and the controller checks the distance's age.
- **The motor board** is a socket in the test script, outside the robot. It holds the last
  value written to each pin, as a PWM chip does. A driver that generates PWM in software
  can behave differently when its process freezes.
- **The heartbeat circuit** is arithmetic: power counts as off 0.1 s after the last rising
  edge on NervLynx's heartbeat pin. No such circuit has been tested on a robot yet. A ROS 2
  robot could use the same circuit, and a motor board with its own command timeout covers both.

## Loose ends

- **ROS 2 Python in one process with timeouts sometimes stopped for no reason** while
  starting to drive (4 of 40 runs), also with nothing else running. No other variant did.
- **One Ctrl-C left the motors on**, in ROS 2 Python with QoS events. It did not happen again in
  147 more tries, and we did not find the cause, so read nothing into it.
- Three rovers ran at a time on 4 cores. Running a stuck controller and a silent IMU again one rover
  at a time, on four of the variants, gave the same picture.

## What this does not cover

Real motors, or how far a robot coasts. A controller that keeps sending a wrong command:
none of these protections would notice. Restarts, by systemd (which NervLynx's service
sets up) or `ros2 launch` with `respawn`. Nav2's
[collision monitor](https://navigation.ros.org/configuration/packages/collision_monitor/configuring-collision-monitor-node.html),
which has a timeout for stale sensors (2 s by default) and which many ROS 2 robots run. Cyclone DDS,
whose QoS events may behave differently.

## Run it yourself

Linux only. With an apt install of ROS 2 Jazzy, `source /opt/ros/jazzy/setup.bash` instead
of the first two commands, and install `ros-jazzy-ros2-control` and `ros-jazzy-ros2-controllers`.

```bash
micromamba create -n ros2 -c robostack-jazzy -c conda-forge ros-jazzy-ros-core \
  ros-jazzy-controller-manager ros-jazzy-diff-drive-controller ros-jazzy-robot-state-publisher \
  cxx-compiler cmake ninja
micromamba activate ros2

python3 -m venv /tmp/nlx && /tmp/nlx/bin/pip install .
cd benchmarks/ros2_comparison/break_the_robot
cmake -S ros2_rover -B ros2_rover/build -DCMAKE_INSTALL_PREFIX=/tmp/break_rover
cmake --build ros2_rover/build --target install
python3 break_robot.py --nervlynx-bin /tmp/nlx/bin --ros2-install /tmp/break_rover --repeats 5 --jobs 3 --output-json results/mine.json
```

That takes about 35 minutes. `--only` and `--faults` pick a part of it.
