# NervLynx and ROS 2 on small boards: study rules

22 December 2026

This study tests one claim: ROS 2 can run on a small Raspberry Pi, but NervLynx takes less setup to get the same robot running on Raspberry Pi OS. The rules below are fixed before any measured run. Every result is published, including the ones NervLynx loses.

## The robot and its job

The robot is a TurtleBot3 Burger with its LDS-02 laser scanner. Its job is based on ROBOTIS’s own [obstacle detection example](https://github.com/ROBOTIS-GIT/turtlebot3/tree/jazzy/turtlebot3_example): drive forward at 0.2 m/s and stop when something is within 0.5 m.

There is no physical robot. One program imitates the two devices plugged into the Pi, the OpenCR motor board and the scanner, over serial ports. Both systems talk to that same program, which records every motor command it receives.

- **ROS 2, as shipped:** ROS 2 Jazzy with ROBOTIS’s unmodified packages, started with their own launch file.
- **ROS 2, tuned:** the same robot with the behaviour rewritten in C++, the lighter Cyclone DDS middleware, and nothing running that the job doesn’t need. This is ROS 2’s best case.
- **NervLynx, as installed:** what our installer gives today, with its dashboard and recording on.
- **NervLynx, tuned:** the optional C++ core, with the dashboard and recording off.

NervLynx needed a new driver for the OpenCR board, written for this study, which will ship with NervLynx.

ROBOTIS’s packages needed two allowances, neither of which changes their code:

- On Jazzy, the robot base expects a different speed message from the one this example sends, so the robot doesn’t move until one setting is changed. We change that setting.
- Their scanner driver only opens a scanner it finds on USB. We answer that one lookup, because the imitation scanner isn’t a USB device.

## Test 1: setup

Each route starts from a clean official system image and ends when the motor board receives its first correct command.

| Route | Starts from | How it installs |
| --- | --- | --- |
| NervLynx | Raspberry Pi OS Lite | Our one-line installer |
| ROS 2 in Docker | Raspberry Pi OS Lite 64-bit | [ROS 2’s Raspberry Pi guide](https://github.com/ros2/ros2_documentation/blob/jazzy/source/How-To-Guides/Installing-on-Raspberry-Pi.rst) |
| ROS 2, ROBOTIS’s guide | Ubuntu Server 24.04 | [ROBOTIS’s setup page](https://emanual.robotis.com/docs/en/platform/turtlebot3/sbc_setup/), which builds from source |
| ROS 2, ready-made packages | Ubuntu Server 24.04 | `apt install` of ROBOTIS’s released packages |

We count commands typed, data downloaded and disk space added. The size of the starting image is listed separately, and each route’s exact commands are published. Install times come from a server, so they are not given as Pi times.

## Test 2: small memory

The same job runs on a 64-bit ARM server with memory capped at 1 GB, then 512 MB, with no swap. Each setup gets five runs of two minutes at each cap. If everything passes at 512 MB, we halve the cap until something fails.

ROBOTIS’s source build is also tried under both caps, with and without the 2 GB of swap their guide recommends for a 2 GB board.

A run passes when all of these hold:

- Nothing crashes or is killed for running out of memory.
- At least 95% of the expected motor commands arrive.
- The robot stops for the obstacle in every trial.

We also record peak memory and CPU.

## Test 3: the original Raspberry Pi 2

The installer runs inside the official 32-bit Raspberry Pi OS images on an emulated Pi 2 processor. It passes if NervLynx installs without compiling anything, every project template passes its own test, and a robot runs after booting on an emulated Pi 2 board.

## What each result lets us say

| Claim | We may say it only if |
| --- | --- |
| “Less setup than ROS 2” | NervLynx needs fewer commands, a smaller download and less disk than every ROS 2 route |
| “Runs in 512 MB” | All five NervLynx runs pass at 512 MB |
| “ROS 2 does not fit in 512 MB” | Every ROS 2 run fails there, as shipped and tuned |
| “Uses less memory” | NervLynx’s highest run is below ROS 2’s lowest, comparing as installed with as shipped, and tuned with tuned |
| “Installs and runs on a Pi 2” | Test 3 passes, and we add “tested in emulation” |

A mixed result is reported as mixed. For example, if NervLynx wins on disk but not on commands, we say exactly that.

## What we expect

These rules were written before the measured runs, but after a trial: one 20-second run of each setup at each cap, on an ARM server, to check that the test works. Trial numbers are not results. They suggest:

- All four setups run the job at 512 MB.
- Tuned ROS 2 and NervLynx use about the same memory, 27 MB each.
- ROS 2 as shipped uses about 145 MB.

Setup is less certain. NervLynx’s installer also adds camera and hardware libraries, close to 400 system packages on Raspberry Pi OS Lite, so it may not win on download or disk.

## What this cannot show

- **Speed on a real Pi:** no Raspberry Pi is used, so there are no Pi speed or power figures.
- **Real memory headroom:** a capped server doesn’t count what the operating system itself uses, so a real 512 MB board has less room than this test gives.
- **Real hardware:** motors, wiring, and radio are not involved.
- **Everything ROS 2 does:** mapping, navigation and its driver library are outside this job, and NervLynx doesn’t replace them.

## Changes and review

ROS 2 developers can comment on these rules before the measured runs. Any later change is listed here with its date and reason, and the code, exact versions and raw results go in the [NervLynx repository](https://github.com/vedantparnaik/nervlynx).

Changes made on 22 December 2026, before the measured memory runs:

- **A lighter NervLynx installer:** trial setups showed that our installer added about 350 MB of camera libraries to every robot. They are now optional ([pull request 17](https://github.com/vedantparnaik/nervlynx/pull/17)). This robot has no camera, so the NervLynx route installs without them. The installation with them is measured and published too.
- **Ubuntu package sources:** both Ubuntu routes need one extra line that ROS 2’s guide gives for the Raspberry Pi image. Without it, ROS 2 doesn’t install.
- **Scanner driver:** the Docker and ready-made package routes now also install ROBOTIS’s released scanner driver, `ros-jazzy-ld08-driver`. We had left it out, so the robot didn’t start.
- **Memory caps:** all six caps, from 1 GB down to 32 MB, run at once instead of one after another.

Changes made on 22 December 2026, after the first full memory run:

- **Memory that the caps missed:** Linux counts a library against the first program that loads it. Earlier runs had already loaded them, so ROS 2 as shipped passed a 128 MB cap while using 143 MB. Each run now starts with an empty file cache, and the test program has its own copy of Python. All six caps are being run again. The first set of results is kept and published.
- **Source builds that run out of memory:** the first run recorded no result when a build without swap ran out of memory, because the recording was stopped too. Those builds are being run again.

Both reruns are finished, except that a time limit cut off one of the 12 source builds. The [results](README.md) are published in the NervLynx repository.

Nobody outside the project reviewed these rules before the runs. Corrections are welcome as an [issue](https://github.com/vedantparnaik/nervlynx/issues).
