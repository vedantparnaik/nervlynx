# Benchmarks and production-confidence checks

Scripts used locally and in CI to measure runtime performance and validate deterministic behavior.

| Script | Purpose |
| --- | --- |
| `benchmark_runtime.py` | Throughput benchmark for the reference pipeline (`--output-json`, `--baseline`). |
| `check_deterministic_replay.py` | Compare generated trace output against a fixture (`tests/fixtures/replay/`). |
| `ros2_comparison/` | The same small rover job on NervLynx and ROS 2: memory, CPU, latency, install size ([results](ros2_comparison/README.md)). |
| `ros2_comparison/break_the_robot/` | How long the motors keep power on each when a node, a process, or a sensor fails ([results](ros2_comparison/break_the_robot/README.md)). |
| `turtlebot3/` | A TurtleBot3 Burger's job on NervLynx and ROS 2: setup from a clean image, and small memory caps ([results](turtlebot3/README.md)). |
| `baselines/` | Versioned JSON baselines for CI regression checks (see `baselines/README.md`). |

## Local usage

```bash
python benchmarks/benchmark_runtime.py --loops 5000
python benchmarks/check_deterministic_replay.py \
  --seed tests/fixtures/replay/seed_trace.jsonl \
  --expected tests/fixtures/replay/expected_trace.jsonl \
  --output logs/replay_actual_trace.jsonl
```

CI runs the benchmark baseline check and deterministic replay on Python 3.11 (see `.github/workflows/ci.yml`).
