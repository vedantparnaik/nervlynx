# Native core

NervLynx runs on pure Python: `pip install nervlynx` compiles nothing and needs no
compiler. A native core is an optional add-on that replaces the runtime's hot path, the
code that runs for every message, with compiled code. Robots are still written in Python,
and node functions run at the same speed as before.

## What moves, and what does not

`robot_core/_core_py.py` is the hot path in Python and the reference for its behaviour:
counters and histograms, the message queue, calling nodes, and sleeping between ticks. A
native core is a module with the same classes.

Every safety decision stays in Python, in `robot_core/live.py`, in one copy: faults,
circuit breakers, the e-stop, liveness checks, the stall guard, and `hard_stop`. A core
reaches them through the runtime's `_node_failed` and `_on_*` methods.

## Choosing one

`NERVLYNX_CORE` is read once, at import:

| Value | Meaning |
| --- | --- |
| `auto` (default) | A compiled core if one is installed and matches this version, else Python |
| `python` | Never a compiled core |
| `rust`, `cpp` | That core, or fail at start-up if it is missing or does not match |

`/stats` and `report.json` say which one ran, as `executor.core`.

## Interface 1

Modules: `nervlynx_core_rust`, `nervlynx_core_cpp`. Each is its own package, built against
Python's stable ABI (3.10), so one wheel per platform covers every Python version.

Names: `INTERFACE = 1`, `Counter`, `Gauge`, `Histogram`, `Waker`, `Slot`, `TopicStats`,
`Executor`, with the constructors, methods, and readable and writable attributes of
`_core_py`. The rules that are easy to miss:

- **Messages** are the Python `robot_core.runtime.Envelope` and `RuntimeMessage`, not new types.
- **Clock**: read the system clock natively only when `type(clock) is SystemClock`. Any other
  clock, such as the simulated one, is called.
- **Errors**: catch `Exception` from `tick` and handlers and pass it to
  `runtime._node_failed(slot, exc, where)`. `KeyboardInterrupt` and other `BaseException`s
  propagate, with `ctx._current_trace` reset and the handler time recorded first.
- **Re-entry**: a node may call `emit` from inside `dispatch` or `run_due_ticks`, and
  `_node_failed` may call `emit` too. Hold no lock or borrow while calling Python.
- **Threads**: any thread may read attributes and use `Counter`, `Gauge`, `Histogram`, and
  `Waker`. Everything else runs on the executor thread.
- **Calling nodes**: look `tick` and `on_message` up on the node at each call, because tests
  and tools replace them.
- **Histogram**: without `buckets`, use `robot_core.core.LATENCY_BUCKETS_S`. Identical to Python up to `reservoir_size` samples; after that, any uniform
  reservoir with a fixed seed will do.
- **Waker**: `set`, `clear`, `is_set`, `wait(timeout_s)`, plus `sleep_until_ns(target_ns)`:
  return at the target or as soon as it is set, without holding the GIL, waking short by a
  learned overshoot exactly as `SystemClock` does, with its outlier cap and its decay.

## The C++ core

[`nervlynx_core_cpp/`](../nervlynx_core_cpp/README.md) is the core NervLynx ships. Each
release has a prebuilt wheel for 64-bit and 32-bit Raspberry Pi OS, x86-64 Linux, macOS,
and Windows, and the [Pi installer](../deploy/pi/README.md) picks the right one, so a Pi
never compiles it. A Rust core with the same interface measured level with it
([numbers](../benchmarks/ros2_comparison/README.md#native-cores)); it is not released, and
stays on the `rust-core` branch as a record.

`tests/test_core_parity.py` checks that every installed core gives the same messages and
faults as Python.
