# A TurtleBot3's job on NervLynx and ROS 2, for small boards

**NervLynx takes less setup.** From a clean system image, it needed 5 commands, a 31 MB download, and 165 MB of disk to get a TurtleBot3 Burger driving. Across three ROS 2 routes, the lowest figures were 10 commands, 348 MB, and 1,378 MB. **ROS 2 does fit on a small board:** it did the same job in 512 MB, and in 128 MB. As installed, NervLynx used about a fifth of its memory, but a tuned ROS 2 setup used slightly less than NervLynx.

Measured on 22 December 2026 on GitHub-hosted ARM servers. **No Raspberry Pi and no real robot was used.** The [rules](RULES.md) were written before the measured runs, and list every change made since. Nobody outside the project has reviewed them yet.

## The job

ROBOTIS's own [obstacle detection example](https://github.com/ROBOTIS-GIT/turtlebot3/tree/jazzy/turtlebot3_example): drive forward at 0.2 m/s, and stop when something is within 0.5 m. [`fake_burger.py`](fake_burger.py) imitates the two devices plugged into the Pi, the OpenCR motor board and the LDS-02 scanner, over serial ports. NervLynx and ROS 2 both talk to it, and it records every motor command.

ROBOTIS's code is unmodified, with two allowances. On Jazzy, the base ignores the example's speed messages until `enable_stamped_cmd_vel` is set to `false`, so we set it. Their scanner driver only opens a USB scanner, so [`udev_lds02.c`](ros2_tuned/udev_lds02.c) answers that one lookup.

NervLynx's OpenCR driver and TurtleBot3 template were written for this study, and ship with it.

## Setup

Each route starts from a clean official image and ends when the robot moves. The commands are in [`setup_routes/`](setup_routes).

| Route | Starts from | Commands | Download | Disk added |
| --- | --- | ---: | ---: | ---: |
| **NervLynx** | Raspberry Pi OS Lite | 5 | 31 MB | 165 MB |
| NervLynx with its camera libraries | Raspberry Pi OS Lite | 5 | 386 MB | 2,008 MB |
| ROS 2 in Docker | Raspberry Pi OS Lite | 10 | 570 MB | 2,588 MB |
| ROS 2, released packages | Ubuntu Server 24.04 | 13 | 387 MB | 1,968 MB |
| ROS 2, ROBOTIS's guide (from source) | Ubuntu Server 24.04 | 36 | 348 MB | 1,378 MB |

- **A robot with a Pi camera loses the size advantage.** With picamera2 and OpenCV, NervLynx is about the size of ROS 2. The ROS 2 routes don't include a camera either.
- The image itself is extra: 557 MB to download for Raspberry Pi OS Lite, and 1,368 MB for Ubuntu Server.
- Each route was measured once with its final commands.
- This study is why the installer no longer adds the camera libraries to every robot.

## Memory

Each setup ran the job five times for two minutes under each memory cap, with no swap. A run passes if nothing crashes or is killed, at least 95% of the motor commands arrive, and the robot stops every time.

| Setup | 1 GB | 512 MB | 256 MB | 128 MB | 64 MB | 32 MB |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| NervLynx, as installed | 5 of 5 | 5 of 5 | 5 of 5 | 5 of 5 | 5 of 5 | 5 of 5 |
| NervLynx, tuned | 5 of 5 | 5 of 5 | 5 of 5 | 5 of 5 | 5 of 5 | 5 of 5 |
| ROS 2, as shipped | 5 of 5 | 5 of 5 | 5 of 5 | 5 of 5 | **0 of 5** | **0 of 5** |
| ROS 2, tuned | 5 of 5 | 5 of 5 | 5 of 5 | 5 of 5 | 5 of 5 | 5 of 5 |

At the 512 MB cap, the median and range of five runs:

| Setup | Memory in use | Peak, with file cache | CPU, one core |
| --- | ---: | ---: | ---: |
| NervLynx, as installed | 28.3 MB (28.3 to 28.3) | 43.6 MB | 2.0% (1.9 to 2.1) |
| NervLynx, tuned: C++ core, no dashboard or recording | 28.2 MB (28.1 to 28.2) | 37.7 MB | 1.6% (1.5 to 1.6) |
| ROS 2, as shipped | 143.3 MB (143.2 to 146.7) | 184.9 MB | 3.4% (3.4 to 3.5) |
| ROS 2, tuned: C++, Cyclone DDS, only the needed programs | 27.4 MB (27.4 to 27.4) | 39.1 MB | 1.7% (1.7 to 1.8) |

- **Tuned ROS 2 uses slightly less memory than NervLynx**, tuned or not. Getting there meant rewriting the behaviour in C++ and replacing the launch file.
- The caps count only the robot's programs. On a real board, the operating system also needs its share, so don't read the 32 MB result as a board size.
- Memory in use is PSS, which splits shared libraries between the programs using them.

### Building ROS 2's TurtleBot3 software on the board

ROBOTIS's guide builds from source on the Pi. Whether that fits depends on swap, which the guide recommends (2 GB) for a 2 GB board:

| Swap | 1 GB cap | 512 MB cap |
| --- | ---: | ---: |
| 2 GB | 3 of 3 built | 2 of 2 built |
| None | **0 of 3** | **0 of 3** |

Every failure was the C++ compiler being killed for lack of memory. The sixth build with swap was cut off by the job's time limit. The two ROS 2 routes with released packages don't build anything, so this doesn't affect them.

## What this lets us say

| Claim | Verdict |
| --- | --- |
| Less setup than ROS 2 | Yes, for a robot without a Pi camera |
| Runs in 512 MB | Yes, on a server with a 512 MB cap |
| ROS 2 does not fit in 512 MB | **No.** It does |
| Uses less memory than ROS 2 | **Only as installed**, against ROS 2 as shipped. Not against tuned ROS 2 |
| Installs and runs on a Raspberry Pi 2 | Yes, tested in emulation ([how](../../deploy/pi/README.md#32-bit-and-the-raspberry-pi-2)) |

It says nothing about speed or power on a real Pi, real motors, or the mapping, navigation, and drivers that ROS 2 has and NervLynx doesn't replace.

## Results and versions

- [`setup-2026-12-22.json`](results/setup-2026-12-22.json): [run](https://github.com/vedantparnaik/nervlynx/actions/runs/50999561249)
- [`memory-2026-12-22.json`](results/memory-2026-12-22.json): [run](https://github.com/vedantparnaik/nervlynx/actions/runs/51023774190)
- [`build-2026-12-22.json`](results/build-2026-12-22.json): the same run
- [`memory-2026-12-22-shared-cache.json`](results/memory-2026-12-22-shared-cache.json): the first full [run](https://github.com/vedantparnaik/nervlynx/actions/runs/50997235142), replaced because libraries already loaded by earlier runs weren't counted against the caps. Passes and failures were the same.

ROS 2 Jazzy with `rclcpp` 28.1.23, Fast DDS (`rmw` 8.4.5) and Cyclone DDS (`rmw` 2.2.4), Python 3.12.3, and ROBOTIS's `jazzy` branches: `turtlebot3` at `0def6a8`, `ld08_driver` at `f051f64`, `coin_d4_driver` at `149fae9`. The released-package routes used `turtlebot3` 2.3.7.

## Run it yourself

Start the `turtlebot3-setup` or `turtlebot3-study` workflow from the Actions tab, on `main` or a fork. Both use GitHub's ARM runners, which are free for public repositories.
