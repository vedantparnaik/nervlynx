"""Chooses what runs the hot path: a compiled core if one is installed, else pure Python.

`NERVLYNX_CORE` is read once, on import: `auto` (the default) takes the first compiled core
that is installed and speaks this version's interface, `python` never uses one, and `rust`
or `cpp` insists on that one and fails if it is missing. See docs/NATIVE_CORE.md.
"""

from __future__ import annotations

import importlib
import os
from types import ModuleType

# Raise this when a class in _core_py gains, loses, or changes something a core must match.
INTERFACE = 1

# Seconds. Spans sub-100us handler calls up to multi-second stalls.
LATENCY_BUCKETS_S: tuple[float, ...] = (
  0.00005,
  0.0001,
  0.00025,
  0.0005,
  0.001,
  0.0025,
  0.005,
  0.01,
  0.025,
  0.05,
  0.1,
  0.25,
  0.5,
  1.0,
  2.5,
  5.0,
)

# In the order `auto` tries them. The Rust core was an experiment, kept on the rust-core branch.
NATIVE_MODULES = {"cpp": "nervlynx_core_cpp", "rust": "nervlynx_core_rust"}


def _load(name: str) -> ModuleType:
  module = importlib.import_module(NATIVE_MODULES[name])
  found = getattr(module, "INTERFACE", None)
  if found != INTERFACE:
    raise ImportError(f"{NATIVE_MODULES[name]} speaks core interface {found}, this NervLynx needs {INTERFACE}: reinstall it")
  return module


def select(choice: str) -> tuple[str, ModuleType]:
  choice = choice.strip().lower() or "auto"
  if choice == "python":
    return "python", importlib.import_module("robot_core._core_py")
  if choice in NATIVE_MODULES:
    return choice, _load(choice)
  if choice != "auto":
    raise ImportError(f"NERVLYNX_CORE={choice!r}: use auto, python, {', '.join(NATIVE_MODULES)}")
  for name in NATIVE_MODULES:
    try:
      return name, _load(name)
    except ImportError:
      continue
  return "python", importlib.import_module("robot_core._core_py")


CORE, _impl = select(os.environ.get("NERVLYNX_CORE", "auto"))

Counter = _impl.Counter
Gauge = _impl.Gauge
Histogram = _impl.Histogram
Waker = _impl.Waker
Slot = _impl.Slot
TopicStats = _impl.TopicStats
Executor = _impl.Executor
