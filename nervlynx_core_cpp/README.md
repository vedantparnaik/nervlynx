# nervlynx-core-cpp

An optional C++ hot path for the NervLynx live runtime. It replaces the code that runs for
every message (metrics, the message queue, calling nodes, and sleeping between ticks) and
leaves everything else in Python: robots are still plain Python, and every safety decision
(faults, circuit breakers, the e-stop, liveness, the stall guard) stays in one copy in
`robot_core/live.py`. See [docs/NATIVE_CORE.md](../docs/NATIVE_CORE.md).

`pip install nervlynx` never needs this, and never compiles anything.

## Install

From a prebuilt wheel (one per platform, built against Python's stable ABI, so it works on
Python 3.10 and later): x86-64 and Arm Linux including 32-bit and 64-bit Raspberry Pi OS,
macOS, and Windows.

On a Pi, the [installer](../deploy/pi/README.md) does this. Elsewhere, download the wheel for
your machine from the [releases page](https://github.com/vedantparnaik/nervlynx/releases)
and `pip install` it.

To build from source instead, you need a C++17 compiler and nothing else (no CMake, no
pybind11): `pip install ./nervlynx_core_cpp`.

## Use

NervLynx picks it up automatically (`NERVLYNX_CORE=auto`). To insist on it, and fail at
start-up if it is missing:

```bash
NERVLYNX_CORE=cpp nervlynx run robot.yaml
```

`/stats` and `report.json` show which core ran, under `executor.core`.

## Test

```bash
NERVLYNX_CORE=cpp pytest -q        # the whole NervLynx suite, on this core
```
