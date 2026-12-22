# NervLynx and ROS 2 on the same small job

One small rover workload, written three times (NervLynx, `rclpy`, `rclcpp`) and run on the
same machine. **These are not Raspberry Pi numbers.** They come from an x86 cloud VM; a Pi
is slower, and the gaps may differ there.

## In short

- **Against ROS 2 in Python**, with every node in one process and default settings, NervLynx
  used about 40% less memory and a third of the CPU, and its commands reached the motors
  about 5 times sooner. Two ROS 2 options narrow that: the experimental `EventsExecutor`
  cuts `rclpy`'s CPU to 8.0% (NervLynx: 6.8%), and Cyclone DDS its memory to 52 MB
  (NervLynx: 39 MB).
- **Against ROS 2 in C++, ROS 2 wins.** Composed `rclcpp` used less than half the CPU and
  slightly less memory (about half as much with Cyclone DDS), with latency several times lower.
- **With one process per node**, NervLynx's mesh uses 14 to 27% less memory than `rclpy` and
  about the same CPU, and `rclcpp` beats both clearly.
- **NervLynx is the smaller install**: 22 MB on top of Python, against 398 MB for a minimal
  ROS 2 from RoboStack.
- At the normal rates every variant kept up: at least 98.7% of commands arrived in every run,
  with a median latency under 2 ms.

## The job

Five nodes: a 100 Hz IMU and a 10 Hz, 360-beam LiDAR (both synthetic), a filter that finds
the nearest obstacle ahead, a controller that answers every IMU reading with a drive
command, and a motor sink that records how old each message is when it arrives. That is
220 messages a second.

## Results

NervLynx 0.2.0 (commit `cdbe47f`) and ROS 2 Jazzy (`rclpy` 7.1.13, `rclcpp` 28.1.23), both on Python 3.14, on a 4-core Intel Xeon VM at 2.1 GHz.
Each figure is the median of 5 runs of 10 s, after 3 s of start-up. ROS 2 uses its default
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

### Install size

| Environment | On disk | Added to Python | Download added |
| --- | ---: | ---: | ---: |
| Python 3.14 and pip | 182 MB | | |
| + NervLynx | 204 MB | 22 MB | 6 MB |
| ROS 2, only what this job needs (`rclpy`, `rclcpp`, two message packages) | 580 MB | 398 MB | 100 MB |
| ROS 2 `ros-core` | 626 MB | 444 MB | 111 MB |

These are RoboStack (conda) packages. They bring in build tools and NumPy's math libraries,
so a trimmed ROS 2 image can be smaller. The official apt packages and Docker images were
not measured, because the test machine could not download them.

## Native cores

NervLynx can run its hot path in a compiled core ([docs/NATIVE_CORE.md](../../docs/NATIVE_CORE.md)).
These runs compare the cores with each other and with composed `rclcpp`, on Python 3.13 and
a different 4-core Xeon VM from the tables above, so compare only within this section.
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
  CPU as `rclcpp` at the normal rates, and somewhat less at ten times.

The C++ core is the one NervLynx kept. The Rust core is on the `rust-core` branch.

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
- Every ROS 2 topic uses default QoS (reliable, depth 10) and a `SingleThreadedExecutor`.

## What this does not measure

Real sensors, camera images, networks between computers, or real-time guarantees. ROS 2
also does things NervLynx does not (SLAM, Nav2, RViz, a large driver ecosystem), and
[the bridge](../../docs/ROS2.md) lets a robot use both.

## Run it yourself

Linux only. Any ROS 2 Jazzy install should work; with an apt install, skip the first two
commands and `source /opt/ros/jazzy/setup.bash` instead.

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
