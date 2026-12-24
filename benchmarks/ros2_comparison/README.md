# NervLynx and ROS 2 on the same small job

One small rover workload, written three times (NervLynx, `rclpy`, `rclcpp`) and run on a
[Raspberry Pi 4](#results-on-a-raspberry-pi-4), an ARM server, and an x86 server.

## In short

**On a Raspberry Pi 4**, with every node in one process:

- Plain `nervlynx run` used 4.1% of one core and 33 MB. ROS 2 in Python used 89.7% and 67 MB on
  its default settings, and 9.8% with its experimental `EventsExecutor`.
- ROS 2 in C++ used 2.8%, or 0.7% with its experimental `EventsExecutor`, and delivered commands
  sooner than NervLynx in every matching setup.

**On the two servers**, comparing plain `nervlynx run` with ROS 2 on its default settings, every
node in one process:

- **Against ROS 2 in Python**, NervLynx used much less memory (32 against 67 MB on ARM, 39
  against 68 MB on x86) and CPU (about a tenth on ARM, a third on x86), and its commands
  reached the motors 5 to 18 times sooner. The experimental `EventsExecutor` narrows the CPU
  gap a lot (ARM: 3.2% against NervLynx's 1.7%; x86: 8.0% against 6.8%), and Cyclone DDS
  narrows the memory gap (52 MB on both).
- **Against ROS 2 in C++, ROS 2 wins.** Composed `rclcpp` used about half the CPU or less,
  with latency several times lower. Memory was about level, and with Cyclone DDS `rclcpp`
  used about half as much. These are NervLynx's Python core. With its optional C++ core and no
  dashboard or recording, it used less CPU than `rclcpp`'s default executor, but more than
  `rclcpp`'s experimental one ([on ARM](#the-c-core-on-arm)).
- **With one process per node**, NervLynx's mesh uses 14 to 37% less memory than `rclpy`, and
  `rclcpp` beats both clearly.
- **NervLynx is the smaller install**: 22 to 26 MB, against about 310 MB for a minimal ROS 2
  from the official packages.
- At the normal rates every variant kept up on the servers: at least 98.7% of commands arrived in every run,
  with a median latency under 2 ms.

## The job

Five nodes: a 100 Hz IMU and a 10 Hz, 360-beam LiDAR (both synthetic), a filter that finds
the nearest obstacle ahead, a controller that answers every IMU reading with a drive
command, and a motor sink that records how old each message is when it arrives. That is
220 messages a second.

## Results on a Raspberry Pi 4

A Raspberry Pi 4 Model B (4 GB, 1.5 GHz) rented from Mythic Beasts, on 23 December 2026, with
NervLynx at commit `bd3ff07`, its optional C++ core, the official ROS 2 Jazzy packages
(`rclpy` 7.1.13, `rclcpp` 28.1.24), and Python 3.12. The variants ran in an Ubuntu 24.04 folder
(chroot) on the host's 6.1 64-bit kernel, with the processor held at full speed. The clock read
1.5 GHz in every sample (one a minute), the temperature peaked at 50 °C, and the board reported no
throttling before or after. The host's disk is on the network, so NervLynx "as shipped", which records
a trace, may differ from a Pi with an SD card. Each figure is the median of 5 runs of 10 s, after
10 s of start-up. CPU stayed within 7% of the median in every variant except composed `rclcpp` with
the `EventsExecutor`, where two runs were higher (0.8% and 1.8%, against 0.7%).

### Pi 4, normal rates

| Variant | Processes | Memory (PSS) | CPU, one core | IMU to motor p50 / p99 | Scan to motor p50 / p99 | Commands delivered |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| NervLynx, as shipped (dashboard + trace recording) | 1 | 33 MB | 4.1% | 0.16 / 0.25 ms | 0.75 / 0.81 ms | 100% |
| NervLynx with the C++ core, as shipped | 1 | 34 MB | 3.0% | 0.12 / 0.21 ms | 0.69 / 0.73 ms | 100% |
| NervLynx, no dashboard or recording | 1 | 32 MB | 2.4% | 0.08 / 0.11 ms | 0.12 / 0.15 ms | 100% |
| NervLynx with the C++ core, no dashboard or recording | 1 | 33 MB | 1.3% | 0.04 / 0.06 ms | 0.07 / 0.08 ms | 100% |
| ROS 2 Python (rclpy) | 1 | 67 MB | 89.7% | 5.03 / 5.60 ms | 5.23 / 5.49 ms | 100% |
| ROS 2 Python (rclpy), experimental EventsExecutor | 1 | 67 MB | 9.8% | 0.76 / 0.86 ms | 0.75 / 0.79 ms | 100% |
| ROS 2 C++ (rclcpp), composed | 1 | 33 MB | 2.8% | 0.02 / 0.02 ms | 0.02 / 0.03 ms | 100% |
| ROS 2 C++ (rclcpp), composed, experimental EventsExecutor | 1 | 33 MB | 0.7% | 0.01 / 0.01 ms | 0.02 / 0.02 ms | 100% |
| NervLynx over its UDP mesh | 5 | 126 MB | 36.8% | 1.28 / 1.59 ms | 2.48 / 3.24 ms | 100% |
| ROS 2 Python (rclpy) | 5 | 201 MB | 68.9% | 2.35 / 3.04 ms | 2.38 / 2.79 ms | 100% |
| ROS 2 C++ (rclcpp) | 5 | 61 MB | 8.6% | 0.40 / 0.57 ms | 0.52 / 0.65 ms | 100% |
| ROS 2 Python (rclpy), Cyclone DDS | 1 | 52 MB | 93.5% | 5.16 / 5.78 ms | 6.08 / 6.15 ms | 100% |
| ROS 2 C++ (rclcpp), composed, Cyclone DDS | 1 | 16 MB | 1.7% | 0.02 / 0.02 ms | 0.03 / 0.04 ms | 100% |
| ROS 2 Python (rclpy), Cyclone DDS | 5 | 172 MB | 70.4% | 2.20 / 3.52 ms | 2.51 / 3.64 ms | 100% |
| ROS 2 C++ (rclcpp), Cyclone DDS | 5 | 30 MB | 5.2% | 0.25 / 0.37 ms | 0.37 / 0.53 ms | 100% |

### Pi 4, ten times the rates (1000 Hz IMU, 100 Hz LiDAR)

Median of 3 runs.

| Variant | Processes | Memory (PSS) | CPU, one core | IMU to motor p50 / p99 | Scan to motor p50 / p99 | Commands delivered |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| NervLynx, as shipped (dashboard + trace recording) | 1 | 36 MB | 41.7% | 0.19 / 0.25 ms | 0.78 / 0.83 ms | 100% |
| NervLynx with the C++ core, as shipped | 1 | 36 MB | 29.3% | 0.13 / 0.18 ms | 0.72 / 0.79 ms | 100% |
| NervLynx, no dashboard or recording | 1 | 35 MB | 24.4% | 0.11 / 0.12 ms | 0.14 / 0.16 ms | 100% |
| NervLynx with the C++ core, no dashboard or recording | 1 | 35 MB | 13.2% | 0.05 / 0.07 ms | 0.08 / 0.10 ms | 100% |
| ROS 2 Python (rclpy) | 1 | 67 MB | 100.1% | 8.15 / 8.57 ms | 8.72 / 9.10 ms | 27% |
| ROS 2 Python (rclpy), experimental EventsExecutor | 1 | 68 MB | 93.0% | 0.73 / 0.87 ms | 0.77 / 1.02 ms | 100% |
| ROS 2 C++ (rclcpp), composed | 1 | 33 MB | 27.2% | 0.02 / 0.02 ms | 0.02 / 0.03 ms | 100% |
| ROS 2 C++ (rclcpp), composed, experimental EventsExecutor | 1 | 33 MB | 7.4% | 0.01 / 0.01 ms | 0.01 / 0.02 ms | 100% |
| NervLynx over its UDP mesh | 5 | 132 MB | 321.3% | 2.61 / 42.68 ms | 3.97 / 10.88 ms | 93% |
| ROS 2 Python (rclpy) | 5 | 202 MB | 358.7% | 16.52 / 20.80 ms | 5.31 / 7.02 ms | 53% |
| ROS 2 C++ (rclcpp) | 5 | 62 MB | 80.5% | 0.41 / 0.71 ms | 0.55 / 0.74 ms | 100% |
| ROS 2 Python (rclpy), Cyclone DDS | 1 | 52 MB | 100.0% | 7.28 / 7.64 ms | 8.09 / 8.42 ms | 27% |
| ROS 2 C++ (rclcpp), composed, Cyclone DDS | 1 | 17 MB | 17.1% | 0.02 / 0.02 ms | 0.02 / 0.03 ms | 100% |

- **ROS 2 in Python on its default settings nearly filled a core at the normal rates**, and at ten
  times the rates delivered 27% of the commands. NervLynx delivered over 99% in every one-process
  run. The experimental `EventsExecutor` kept up too, using 93% of a core.
- **ROS 2 in C++ delivered commands soonest in every matching setup**, and with its `EventsExecutor`
  used the least CPU. NervLynx's C++ core, without dashboard and recording, used about half the CPU
  of `rclcpp`'s default executor and about twice that of its `EventsExecutor`.
- **NervLynx's mesh is its weak spot.** With one process per node at ten times the rates it used
  more than three cores, lost 7% of the commands, and had a p99 delay of 43 ms. `rclcpp` lost none
  and used less than one core. `rclpy` lost 47%.

To repeat it on a Pi 4 or newer with a 64-bit kernel (`uname -m` says `aarch64`), 4 GB of free disk,
`curl`, a correct clock, and nothing else running:

```bash
curl -fsSL https://raw.githubusercontent.com/vedantparnaik/nervlynx/main/benchmarks/ros2_comparison/run_on_pi.sh | sudo bash
```

It takes about an hour and carries on if you disconnect. The [script](run_on_pi.sh) says how to
follow it and how to remove everything.

## Results on an ARM server

NervLynx 0.2.0 (commit `e30c74f`) and the official ROS 2 Jazzy packages (`rclpy` 7.1.13, `rclcpp` 28.1.23), on
Python 3.12, on a GitHub-hosted runner: 4 cores of an Arm Neoverse-N2, a server chip much
faster than a Pi's. Each figure is the median of 5 runs of 10 s, after 3 s of start-up. ROS 2
uses its default middleware (Fast DDS) unless the row says otherwise.

The runner is a virtual machine on shared hardware, so other tenants can add noise. The runs
agreed closely: in the one-process rows CPU stayed within 15% of the median.

### Every node in one process

| Variant | Processes | Memory (PSS) | CPU, one core | IMU to motor p50 / p99 | Scan to motor p50 / p99 | Commands delivered |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| NervLynx, as shipped (dashboard + trace recording) | 1 | 32 MB | 1.7% | 0.05 / 0.10 ms | 0.25 / 0.28 ms | 100% |
| NervLynx, no dashboard or recording | 1 | 32 MB | 0.7% | 0.02 / 0.05 ms | 0.03 / 0.05 ms | 100% |
| ROS 2 Python (rclpy) | 1 | 67 MB | 18.3% | 0.96 / 1.03 ms | 1.00 / 1.04 ms | 100% |
| ROS 2 Python (rclpy), experimental EventsExecutor | 1 | 67 MB | 3.2% | 0.24 / 0.29 ms | 0.24 / 0.29 ms | 100% |
| ROS 2 C++ (rclcpp), composed | 1 | 32 MB | 0.8% | 0.01 / 0.02 ms | 0.01 / 0.02 ms | 100% |
| ROS 2 Python (rclpy), Cyclone DDS | 1 | 52 MB | 19.1% | 1.00 / 1.07 ms | 0.97 / 1.02 ms | 100% |
| ROS 2 C++ (rclcpp), composed, Cyclone DDS | 1 | 16 MB | 0.5% | 0.01 / 0.02 ms | 0.01 / 0.02 ms | 100% |

### One process per node

| Variant | Processes | Memory (PSS) | CPU, one core | IMU to motor p50 / p99 | Scan to motor p50 / p99 | Commands delivered |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| NervLynx over its UDP mesh | 5 | 126 MB | 10.9% | 0.39 / 0.53 ms | 0.77 / 0.96 ms | 100% |
| ROS 2 Python (rclpy) | 5 | 201 MB | 15.2% | 0.57 / 0.69 ms | 0.76 / 1.04 ms | 100% |
| ROS 2 C++ (rclcpp) | 5 | 60 MB | 3.3% | 0.16 / 0.25 ms | 0.28 / 0.36 ms | 100% |
| ROS 2 Python (rclpy), Cyclone DDS | 5 | 171 MB | 15.6% | 0.55 / 0.66 ms | 0.75 / 1.03 ms | 100% |
| ROS 2 C++ (rclcpp), Cyclone DDS | 5 | 29 MB | 2.6% | 0.15 / 0.22 ms | 0.25 / 0.36 ms | 100% |

### Ten times the rates (1000 Hz IMU, 100 Hz LiDAR)

Median of 3 runs. `rclpy`'s default executor had used up a full core here.

| Variant | Processes | Memory (PSS) | CPU, one core | IMU to motor p50 / p99 | Scan to motor p50 / p99 | Commands delivered |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| NervLynx, as shipped (dashboard + trace recording) | 1 | 34 MB | 13.1% | 0.05 / 0.07 ms | 0.25 / 0.28 ms | 100% |
| NervLynx, no dashboard or recording | 1 | 34 MB | 5.2% | 0.02 / 0.03 ms | 0.03 / 0.04 ms | 100% |
| ROS 2 Python (rclpy) | 1 | 67 MB | 100.0% | 0.91 / 1.12 ms | 1.30 / 1.37 ms | 100% |
| ROS 2 Python (rclpy), experimental EventsExecutor | 1 | 67 MB | 26.0% | 0.20 / 0.24 ms | 0.21 / 0.28 ms | 100% |
| ROS 2 C++ (rclcpp), composed | 1 | 33 MB | 7.2% | 0.01 / 0.01 ms | 0.01 / 0.01 ms | 100% |
| NervLynx over its UDP mesh | 5 | 131 MB | 94.8% | 0.37 / 0.71 ms | 0.75 / 1.02 ms | 100% |
| ROS 2 Python (rclpy) | 5 | 201 MB | 139.8% | 0.52 / 0.85 ms | 0.72 / 1.22 ms | 100% |
| ROS 2 C++ (rclcpp) | 5 | 61 MB | 27.4% | 0.15 / 0.23 ms | 0.21 / 0.33 ms | 100% |

## Results on x86

NervLynx 0.2.0 (commit `cdbe47f`) and ROS 2 Jazzy (`rclpy` 7.1.13, `rclcpp` 28.1.23), both
on Python 3.14, on a 4-core Intel Xeon VM at 2.1 GHz. Each figure is the median of 5 runs of 10 s, after 3 s of start-up. ROS 2 uses its default
middleware (Fast DDS) unless the row says otherwise.

### Every node in one process

| Variant | Processes | Memory (PSS) | CPU, one core | IMU to motor p50 / p99 | Scan to motor p50 / p99 | Commands delivered |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| NervLynx, as shipped (dashboard + trace recording) | 1 | 39 MB | 6.8% | 0.22 / 0.56 ms | 0.35 / 0.67 ms | 100% |
| NervLynx, no dashboard or recording | 1 | 39 MB | 4.6% | 0.11 / 0.30 ms | 0.07 / 0.13 ms | 100% |
| ROS 2 Python (rclpy) | 1 | 68 MB | 21.7% | 1.17 / 2.26 ms | 1.13 / 2.15 ms | 100% |
| ROS 2 Python (rclpy), experimental EventsExecutor | 1 | 68 MB | 8.0% | 0.52 / 1.32 ms | 0.48 / 1.00 ms | 100% |
| ROS 2 C++ (rclcpp), composed | 1 | 36 MB | 2.7% | 0.03 / 0.08 ms | 0.04 / 0.11 ms | 100% |
| ROS 2 Python (rclpy), Cyclone DDS | 1 | 52 MB | 23.0% | 1.26 / 2.66 ms | 1.19 / 2.66 ms | 100% |
| ROS 2 C++ (rclcpp), composed, Cyclone DDS | 1 | 20 MB | 2.3% | 0.04 / 0.13 ms | 0.04 / 0.10 ms | 100% |

### One process per node

| Variant | Processes | Memory (PSS) | CPU, one core | IMU to motor p50 / p99 | Scan to motor p50 / p99 | Commands delivered |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| NervLynx over its UDP mesh | 5 | 147 MB | 25.6% | 1.01 / 2.83 ms | 1.47 / 3.43 ms | 100% |
| ROS 2 Python (rclpy) | 5 | 202 MB | 28.6% | 1.60 / 4.03 ms | 1.60 / 3.28 ms | 100% |
| ROS 2 C++ (rclcpp) | 5 | 67 MB | 9.6% | 0.77 / 2.76 ms | 0.69 / 1.68 ms | 100% |
| ROS 2 Python (rclpy), Cyclone DDS | 5 | 172 MB | 27.3% | 1.46 / 3.83 ms | 1.45 / 3.23 ms | 100% |
| ROS 2 C++ (rclcpp), Cyclone DDS | 5 | 36 MB | 7.0% | 0.67 / 2.35 ms | 0.57 / 2.85 ms | 100% |

### Ten times the rates (1000 Hz IMU, 100 Hz LiDAR)

Median of 3 runs.

| Variant | Processes | Memory (PSS) | CPU, one core | IMU to motor p50 / p99 | Scan to motor p50 / p99 | Commands delivered |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| NervLynx, as shipped (dashboard + trace recording) | 1 | 42 MB | 39.3% | 0.07 / 0.17 ms | 0.24 / 0.44 ms | 100% |
| NervLynx, no dashboard or recording | 1 | 41 MB | 28.4% | 0.03 / 0.09 ms | 0.04 / 0.09 ms | 100% |
| ROS 2 Python (rclpy) | 1 | 68 MB | 88.5% | 0.48 / 1.10 ms | 0.46 / 1.29 ms | 100% |
| ROS 2 Python (rclpy), experimental EventsExecutor | 1 | 69 MB | 38.9% | 0.28 / 0.56 ms | 0.26 / 0.54 ms | 99% |
| ROS 2 C++ (rclcpp), composed | 1 | 36 MB | 13.7% | 0.02 / 0.05 ms | 0.02 / 0.04 ms | 100% |
| NervLynx over its UDP mesh | 5 | 153 MB | 140.9% | 0.60 / 1.78 ms | 1.07 / 2.34 ms | 100% |
| ROS 2 Python (rclpy) | 5 | 203 MB | 147.7% | 0.83 / 2.04 ms | 0.99 / 2.33 ms | 99% |
| ROS 2 C++ (rclcpp) | 5 | 67 MB | 46.6% | 0.38 / 1.06 ms | 0.41 / 0.99 ms | 100% |

Every run is in [`results/`](results/).

## Install size

| | Added on disk | Download |
| --- | ---: | ---: |
| NervLynx, ARM | 26 MB | |
| ROS 2, only what this job needs, ARM, official apt packages | 309 MB | 66 MB |
| ROS 2 `ros-core`, ARM, official apt packages | 346 MB | 72 MB |
| NervLynx, x86 | 22 MB | 6 MB |
| ROS 2, only what this job needs, x86, RoboStack (conda) packages | 398 MB | 100 MB |
| ROS 2 `ros-core`, x86, RoboStack (conda) packages | 444 MB | 111 MB |

All of it is on top of Python itself. "Only what this job needs" is `rclpy`, `rclcpp`, two
message packages, and Fast DDS. The apt figures are what apt reports on a clean Ubuntu 24.04
with Python and without recommended packages. Both kinds of package bring in build tools, so
a trimmed ROS 2 image can be smaller.

## Native cores

NervLynx can run its hot path in a compiled core ([docs/NATIVE_CORE.md](../../docs/NATIVE_CORE.md)).
These runs compare the cores with each other and with composed `rclcpp`, on Python 3.13 and
a different 4-core Xeon VM from the tables above, so compare only within these two tables.
Rows are without dashboard and recording, like the ROS 2 row, unless they say "as shipped".

At the normal rates (median of 6 runs of 5 s):

| Variant | Memory (PSS) | CPU, one core (range) | IMU to motor p50 / p99 |
| --- | ---: | ---: | ---: |
| 0.2.0 as released | 35 MB | 2.3% (1.9 to 2.8) | 0.05 / 0.09 ms |
| Python | 35 MB | 1.7% (1.6 to 2.1) | 0.04 / 0.08 ms |
| Rust core | 35 MB | 1.5% (1.2 to 2.1) | 0.03 / 0.05 ms |
| C++ core | 37 MB | 1.4% (1.2 to 2.1) | 0.03 / 0.06 ms |
| ROS 2 C++ (rclcpp), composed | 36 MB | 1.7% (1.2 to 1.8) | 0.02 / 0.04 ms |
| 0.2.0 as released, as shipped | 35 MB | 3.8% (3.2 to 4.8) | 0.11 / 0.19 ms |
| Python, as shipped | 36 MB | 2.1% (1.9 to 2.7) | 0.06 / 0.12 ms |
| Rust core, as shipped | 36 MB | 1.9% (1.8 to 2.6) | 0.06 / 0.09 ms |
| C++ core, as shipped | 37 MB | 1.8% (1.8 to 2.6) | 0.06 / 0.13 ms |

At ten times the rates (median of 4 runs of 5 s):

| Variant | Memory (PSS) | CPU, one core (range) | IMU to motor p50 / p99 |
| --- | ---: | ---: | ---: |
| 0.2.0 as released | 37 MB | 14.7% (14.2 to 16.1) | 0.03 / 0.07 ms |
| Python | 37 MB | 10.4% (9.2 to 10.5) | 0.02 / 0.05 ms |
| Rust core | 37 MB | 7.0% (5.8 to 8.5) | 0.01 / 0.03 ms |
| C++ core | 38 MB | 6.6% (6.0 to 7.4) | 0.01 / 0.03 ms |
| ROS 2 C++ (rclcpp), composed | 36 MB | 8.9% (7.7 to 9.0) | 0.005 / 0.02 ms |
| 0.2.0 as released, as shipped | 37 MB | 30.7% (24.8 to 36.9) | 0.06 / 0.12 ms |
| Python, as shipped | 38 MB | 13.9% (13.2 to 14.6) | 0.04 / 0.10 ms |
| Rust core, as shipped | 38 MB | 11.9% (10.5 to 12.8) | 0.03 / 0.07 ms |
| C++ core, as shipped | 39 MB | 11.7% (11.1 to 12.6) | 0.03 / 0.09 ms |

- **Most of the saving is in the Python code**, not in a compiled core.
- **Rust and C++ are level**: the difference between them is smaller than between runs.
- **`rclcpp` still delivers a command soonest.** With either core NervLynx uses about as much
  CPU as `rclcpp` at the normal rates, and somewhat less at ten times. `rclcpp`'s lighter
  `EventsExecutor` was not measured here; it is in the ARM tables below.

The C++ core is the one NervLynx kept. The Rust core is on the `rust-core` branch.

### The C++ core on ARM

On the same kind of GitHub runner as the ARM tables above (4 cores of an Arm Neoverse-N2, a
server chip, not a Raspberry Pi), with the official ROS 2 packages. Runs were interleaved, with
the order reversed every other round. NervLynx rows are without dashboard and recording, like
the ROS 2 rows, unless they say "as shipped".

At the normal rates (median of 10 runs of 10 s):

| Variant | Memory (PSS) | CPU, one core (range) | IMU to motor p50 / p99 |
| --- | ---: | ---: | ---: |
| Python core | 32 MB | 0.66% (0.59 to 0.72) | 0.016 / 0.040 ms |
| C++ core | 33 MB | 0.54% (0.42 to 0.62) | 0.010 / 0.031 ms |
| Python core, as shipped | 32 MB | 1.11% (1.07 to 1.21) | 0.035 / 0.067 ms |
| C++ core, as shipped | 34 MB | 0.92% (0.83 to 0.99) | 0.028 / 0.056 ms |
| ROS 2 C++ (rclcpp), composed | 33 MB | 0.84% (0.79 to 0.90) | 0.007 / 0.017 ms |
| ROS 2 C++ (rclcpp), composed, Cyclone DDS | 16 MB | 0.50% (0.48 to 0.54) | 0.007 / 0.019 ms |
| ROS 2 C++ (rclcpp), composed, experimental EventsExecutor | 33 MB | 0.28% (0.27 to 0.29) | 0.004 / 0.017 ms |
| ROS 2 Python (rclpy) | 67 MB | 17.82% (17.36 to 18.57) | 0.928 / 1.001 ms |

At ten times the rates (median of 6 runs of 10 s):

| Variant | Memory (PSS) | CPU, one core (range) | IMU to motor p50 / p99 |
| --- | ---: | ---: | ---: |
| Python core | 34 MB | 4.03% (3.87 to 4.20) | 0.015 / 0.027 ms |
| C++ core | 35 MB | 2.18% (2.06 to 2.27) | 0.007 / 0.016 ms |
| Python core, as shipped | 35 MB | 7.82% (7.52 to 7.98) | 0.030 / 0.047 ms |
| C++ core, as shipped | 36 MB | 5.75% (5.48 to 5.89) | 0.021 / 0.034 ms |
| ROS 2 C++ (rclcpp), composed | 33 MB | 6.76% (6.35 to 7.05) | 0.006 / 0.008 ms |
| ROS 2 C++ (rclcpp), composed, Cyclone DDS | 16 MB | 3.87% (3.72 to 3.96) | 0.005 / 0.008 ms |
| ROS 2 C++ (rclcpp), composed, experimental EventsExecutor | 33 MB | 1.85% (1.78 to 2.01) | 0.004 / 0.007 ms |
| ROS 2 Python (rclpy) | 67 MB | 100.02% (100.01 to 100.03) | 0.860 / 1.037 ms |

- **ROS 2 C++ can still use the least CPU.** With its experimental `EventsExecutor`, `rclcpp`
  used about half the CPU of NervLynx's C++ core at the normal rates, and about 15% less at
  ten times.
- **Against `rclcpp`'s default executor, the C++ core used less CPU**: about a third less at the
  normal rates and two thirds less at ten times, without dashboard and recording. As shipped it
  used slightly more than default `rclcpp` at the normal rates, and slightly less at ten times.
  Against Cyclone DDS it was level at the normal rates and used less at ten times.
- **`rclcpp` delivers a command soonest** with either executor, though every C++ row is under
  0.04 ms at the median.
- A first run landed on a newer chip (Neoverse-V3) and did not include `EventsExecutor`. It
  agrees with the points above, except that as shipped the C++ core came out level with default
  `rclcpp` at the normal rates. Its results are in the
  `arm64_cpp_core_first_run` files.

## How to read this

- **"As shipped"** is plain `nervlynx run`, with its dashboard and trace recording on. The
  ROS 2 rows run neither, so compare them with the "no dashboard or recording" row for
  like-for-like work.
- **Within one process, NervLynx passes Python objects by reference**; `rclpy` serialises
  each message through the middleware. That explains much of the difference. Composed
  `rclcpp` passes pointers, which is why it is fastest.
- **Memory is PSS**, which divides shared libraries between the processes using them. RSS is
  in the JSON.
- NervLynx's memory rose by about 3 MB between 3 s and 150 s of running, as its metrics
  history filled; `rclpy`'s rose by about 1 MB and `rclcpp`'s by less. The tables were
  measured early, so add that for a long run.
- CPU is a percentage of one core. ROS 2 processes were started directly, without
  `ros2 launch`, which would add a process of its own.
- Latency is lower at ten times the rates, probably because the CPU has less time to go idle
  between messages. Compare within a table, not across them.
- The ARM server and x86 tables were measured before NervLynx's runtime was made cheaper (#10) and before
  its C++ core existed (#11). [Native cores](#native-cores) shows what those change.
- The two servers also differ in Python version and in who built ROS 2, so the difference
  between them is not purely ARM against x86.
- Every ROS 2 topic uses default QoS (reliable, depth 10) and a `SingleThreadedExecutor`.

## What this does not measure

What happens when something fails: that is [Break the robot](break_the_robot/README.md).

Real sensors, camera images, networks between computers, or real-time guarantees. ROS 2
also does things NervLynx does not (SLAM, Nav2, RViz, a large driver ecosystem), and
[the bridge](../../docs/ROS2.md) lets a robot use both.

## Run it yourself

The `ros2-comparison` workflow in the Actions tab repeats the ARM run on a free GitHub runner.

On your own machine it needs Linux. Any ROS 2 Jazzy install should work; with an apt install,
skip the first two commands and `source /opt/ros/jazzy/setup.bash` instead. Install both
`ros-jazzy-rmw-fastrtps-cpp` and `ros-jazzy-rmw-cyclonedds-cpp`.

```bash
micromamba create -n ros2 -c robostack-jazzy -c conda-forge \
  ros-jazzy-ros-core ros-jazzy-rmw-cyclonedds-cpp cxx-compiler cmake ninja
micromamba activate ros2

python3 -m venv /tmp/nlx && /tmp/nlx/bin/pip install .
cd benchmarks/ros2_comparison
cmake -S rclcpp_rover -B rclcpp_rover/build && cmake --build rclcpp_rover/build
python3 compare.py --nervlynx-bin /tmp/nlx/bin --seconds 10 --warmup-s 3 --output-json results/mine.json
```

That takes about 15 minutes. `--repeats 1 --seconds 2` is a one-minute check, `--only`
picks variants, and `--scale 10` multiplies the rates. Keep the machine otherwise idle.
Results from a Raspberry Pi are very welcome: open a pull request with the JSON file.
